# -*- coding: utf-8 -*-
"""融合总控离线回归测试：底盘、贯入剪切、驻车联锁、串口冲突与全局急停。"""

from __future__ import annotations

import json
import math
import os
import struct
import sys
import tempfile
import threading
import time
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

import numpy as np

FUSION_DIR = Path(__file__).resolve().parents[1]
PROJECT_ROOT = FUSION_DIR.parent
for p in (str(PROJECT_ROOT), str(PROJECT_ROOT / "pen"), str(PROJECT_ROOT / "pen" / "vendor"), str(FUSION_DIR)):
    if p not in sys.path:
        sys.path.insert(0, p)

from openpyxl import load_workbook
from PySide6.QtCore import QEvent, QPoint, QPointF, Qt
from PySide6.QtGui import QFont, QFontDatabase, QFontMetrics, QKeyEvent, QWheelEvent
from PySide6.QtTest import QTest
from PySide6.QtWidgets import QApplication, QLabel, QPushButton, QVBoxLayout, QWidget

from can_sdo_feedback import OBJECTS, crc16_ccitt
from chassis_control import ControlSession
from chassis_diagnostic import encode_command, xor_checksum
from main import FusionMainWindow, OverloadProtection, PenMotorWorker
from main_window import (
    CHASSIS_DRIVE_MODE_CLICK,
    CHASSIS_DRIVE_MODE_HOLD,
    SENSOR_MODE_DAQ,
    SENSOR_MODE_RS485,
)
from port_selector import choose_chassis_port, choose_pen_port, choose_sensor_port
from steering_wheel import (
    GEAR_DRIVE,
    GEAR_JOYSTICK,
    GEAR_REVERSE,
    GEAR_SPIN,
    compute_wheel_velocity,
)


class FakeSerial:
    def __init__(self, *args, **kwargs) -> None:
        self.is_open = False
        self.frames: list[bytes] = []
        self.port = None
        self.dtr = False
        self.rts = False
        self.receive_bytes = bytearray()

    @property
    def in_waiting(self) -> int:
        return len(self.receive_bytes)

    def read(self, size: int) -> bytes:
        data = bytes(self.receive_bytes[:size])
        del self.receive_bytes[:size]
        return data

    def open(self) -> None:
        self.is_open = True

    def close(self) -> None:
        self.is_open = False

    def write(self, frame: bytes) -> int:
        self.frames.append(frame)
        return len(frame)


def _finish(frame: bytearray) -> bytes:
    struct.pack_into("<H", frame, len(frame) - 3, crc16_ccitt(frame[:-3]))
    frame[-1] = 0x7F
    return bytes(frame)


def _dynamic_frame(
    nodes=(1, 3, 2, 4),
    valid=0xFFF,
    fresh=0xFFF,
    unsupported=0,
    zero_values=False,
    velocity_raws=None,
) -> bytes:
    frame = bytearray(250)
    frame[:5] = b"\x7e\xe2\x01\xfa\x00"
    struct.pack_into("<II", frame, 5, 9, 123456)
    frame[13:15] = bytes((12, 4))
    values = [-100, -123, 2000, 0x37, 0, 3270, 25, -1638, 3, 3, 600, 5000]
    if zero_values:
        values = [0] * 12
    for target, node in enumerate(nodes):
        offset = 15 + target * 58
        struct.pack_into("<BHHH", frame, offset, node, valid, fresh, unsupported)
        widths = sum((OBJECTS[i]["width"] - 1) << (i * 2) for i in range(12))
        frame[offset + 7 : offset + 10] = widths.to_bytes(3, "little")
        for i, val in enumerate(values):
            if i == 1 and velocity_raws is not None:
                val = velocity_raws[target]
            struct.pack_into("<I", frame, offset + 10 + i * 4, val & 0xFFFFFFFF)
    return _finish(frame)


def _object_frame(field=12, raw=0x20192, nodes=(1, 3, 2, 4), flags=3) -> bytes:
    frame = bytearray(82)
    frame[:5] = b"\x7e\xe3\x01\x52\x00"
    struct.pack_into("<II", frame, 5, 10, 123456)
    meta = OBJECTS[field]
    frame[13] = field
    struct.pack_into("<H", frame, 14, meta["index"])
    frame[16:19] = bytes((meta["subindex"], int(meta["is_signed"]), 4))
    for target, node in enumerate(nodes):
        struct.pack_into(
            "<BBBIII", frame, 19 + target * 15, node, flags, meta["width"], raw & 0xFFFFFFFF, 200, 0
        )
    return _finish(frame)


def _compact_frame() -> bytes:
    original = _dynamic_frame() + _object_frame()
    frame = bytearray(8 + len(original) + 3)
    frame[:3] = b"\x7e\xe4\x01"
    struct.pack_into("<H", frame, 3, len(frame))
    frame[5] = 0
    struct.pack_into("<H", frame, 6, len(original))
    frame[8:-3] = original
    return _finish(frame)


class TestFusionControl(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.app = QApplication.instance() or QApplication([])
        for fp in (r"C:\Windows\Fonts\msyh.ttc", r"C:\Windows\Fonts\msyhbd.ttc"):
            if os.path.isfile(fp):
                QFontDatabase.addApplicationFont(fp)
        cls.app.setFont(QFont("Microsoft YaHei UI", 9))

    def setUp(self) -> None:
        self._tmpdir = tempfile.TemporaryDirectory()
        self.ini_path = os.path.join(self._tmpdir.name, "fusion_test.ini")
        self.fake_ports = [
            SimpleNamespace(device="COM3", description="CH9102 Chassis", vid=0x1A86, pid=0x55D4),
            SimpleNamespace(device="COM6", description="USB-SERIAL-B Motor", vid=0x1A86, pid=0x7523),
        ]
        self._ports_patch = patch("main.serial.tools.list_ports.comports", return_value=self.fake_ports)
        self._ports_patch.start()
        self.window = FusionMainWindow(settings_path=self.ini_path)

    def tearDown(self) -> None:
        ctrl = self.window.controller
        if ctrl.chassis_worker is not None:
            ctrl.disconnect_chassis()
            self._pump_until(lambda: ctrl.chassis_worker is None)
        if ctrl.pen_motor_worker is not None:
            ctrl.pen_motor_worker.stop()
            ctrl.pen_motor_worker = None
        if ctrl.sensor_worker is not None:
            ctrl.sensor_worker.stop()
            ctrl.sensor_worker = None
        if ctrl.imu_worker is not None:
            ctrl.imu_worker.stop()
            ctrl.imu_worker = None
        self.window.close()
        self.app.processEvents()
        self._ports_patch.stop()
        self._tmpdir.cleanup()

    def _pump_until(self, predicate, timeout: float = 2.5) -> None:
        deadline = time.monotonic() + timeout
        while not predicate() and time.monotonic() < deadline:
            self.app.processEvents()
            QTest.qWait(10)
        self.assertTrue(predicate())

    def test_startup_no_serial_compact_layout_theme_and_ini(self) -> None:
        with patch("main.serial.Serial") as factory:
            for width, height in ((1280, 760), (1600, 900)):
                self.window.resize(width, height)
                self.window.show()
                self.app.processEvents()
                scroll = self.window._find_child("controlScrollArea")
                scroll_widget = self.window._find_child("controlScrollWidget")
                self.assertLessEqual(
                    scroll_widget.minimumSizeHint().width(),
                    scroll.viewport().width() + 4,
                    f"{width}x{height} 融合左栏出现水平溢出",
                )
            factory.assert_not_called()

        self.assertTrue(all(not b.isEnabled() for b in self.window.chassis_buttons))
        self.assertTrue(all(not b.isEnabled() for b in self.window.chassis_distance_buttons))
        self.assertEqual(self.window.selected_chassis_port(), "COM3")
        self.assertEqual(self.window.selected_pen_port(), "COM6")
        self.assertIsNotNone(self.window.vision_panel.get_extrinsics_data())
        self.assertIn("外参:已载入", self.window.vision_panel.extrinsics_label.text())

        # 主题与面板模式切换
        self.assertTrue(self.window._dark_theme)
        self.window.toggle_theme()
        self.assertFalse(self.window._dark_theme)
        self.window.toggle_theme()

        self.window.set_control_mode("chassis")
        self.assertTrue(self.window._find_child("chassisGroup").isVisible())
        self.assertFalse(self.window._find_child("penGroup").isVisible())
        self.window.set_control_mode("all")
        self.assertTrue(self.window._find_child("penGroup").isVisible())

        # INI 参数持久化 (mm/s + mm)
        self.window._find_child("chassisSpeedSpin").setValue(35.0)
        self.window._find_child("chassisDistSpin").setValue(180.0)
        self.window._find_child("penForceLimitSpin").setValue(24.0)
        self.window.close()
        window2 = FusionMainWindow(settings_path=self.ini_path)
        self.assertAlmostEqual(window2._find_child("chassisSpeedSpin").value(), 35.0, places=1)
        self.assertAlmostEqual(window2._find_child("chassisDistSpin").value(), 180.0, places=1)
        self.assertAlmostEqual(window2._find_child("penForceLimitSpin").value(), 24.0, places=1)
        window2.close()

        # 旧版 m/s 与超量程上下限 INI 自动迁移及上限钳位 (50.0 N / 2.00 N·m)
        legacy_ini = os.path.join(self._tmpdir.name, "legacy_speed.ini")
        with open(legacy_ini, "w", encoding="utf-8") as fh:
            fh.write("[params]\nchassisSpeedSpin=0.035\npenForceLimitSpin=120.0\ncutTorqueLimitSpin=8.0\n")
        window_mig = FusionMainWindow(settings_path=legacy_ini)
        self.assertAlmostEqual(window_mig._find_child("chassisSpeedSpin").value(), 35.0, places=1)
        self.assertAlmostEqual(window_mig._find_child("penForceLimitSpin").value(), 50.0, places=1)
        self.assertAlmostEqual(window_mig._find_child("cutTorqueLimitSpin").value(), 2.00, places=2)
        self.assertAlmostEqual(window_mig.controller.protection._force_limit, 50.0, places=2)
        self.assertAlmostEqual(window_mig.controller.protection._torque_limit, 2.00, places=2)
        window_mig.close()

    def test_port_conflict_is_blocked(self) -> None:
        ctrl = self.window.controller
        link = FakeSerial()
        with patch("main.serial.Serial", return_value=link):
            ctrl.connect_chassis("COM3")
            self._pump_until(lambda: self.window.chassis_buttons[0].isEnabled())
            ctrl.connect_pen_motor("COM3")
            self.app.processEvents()
            self.assertIsNone(ctrl.pen_motor_worker)
            self.assertIn("串口冲突", self.window.statusBar().currentMessage())

    def test_chassis_sdo_e4_monitoring_and_hold_stop_lifecycle(self) -> None:
        link = FakeSerial()
        link.receive_bytes.extend(_compact_frame())
        ctrl = self.window.controller
        with patch("main.serial.Serial", return_value=link):
            ctrl.connect_chassis("COM3")
            self._pump_until(
                lambda: self.window.chassis_buttons[0].isEnabled()
                and ctrl.chassis_worker.session.snapshot()["sdo_frames"] >= 2
            )
            self.app.processEvents()
            self.assertEqual(self.window.motor_table.item(0, 0).text(), "A / 1")
            self.assertEqual(self.window.motor_table.item(0, 1).text(), "-100")
            self.assertEqual(self.window.motor_table.item(0, 2).text(), "-12.3")
            self.assertEqual(self.window.motor_table.item(0, 6).text(), "0x0037")
            self.assertEqual(self.window.motor_table.item(0, 8).text(), "7/7 项新鲜")
            # 扩展 SDO 诊断表同步刷新
            self.assertIn("%", self.window.sdo_extra_table.item(0, 1).text())

            # 断开前连发 10 帧零速
            ctrl.disconnect_chassis()
            self._pump_until(lambda: ctrl.chassis_worker is None)
        self.assertEqual(link.frames[-10:], [encode_command()] * 10)
        self.assertFalse(link.is_open)

    def test_park_interlock_and_global_emergency_stop(self) -> None:
        link = FakeSerial()
        ctrl = self.window.controller
        with patch("main.serial.Serial", return_value=link):
            ctrl.connect_chassis("COM3")
            self._pump_until(lambda: self.window.chassis_buttons[0].isEnabled())

            # 挂载不启动真实串口线程的 PenMotorWorker 队列
            pen_worker = PenMotorWorker("COM6")
            ctrl.pen_motor_worker = pen_worker

            # 1. 开启驻车联锁且正在贯入采集 -> 持续前进按钮被拦截
            self.window.set_pen_acq_checked(True)
            self.window._find_child("chassisFwdBtn").click()
            self.assertFalse(ctrl.chassis_worker.session.snapshot()["moving"])
            self.assertFalse(ctrl.chassis_worker.is_continuous_drive_active())
            self.assertIn("驻车联锁", self.window.statusBar().currentMessage())

            # 2. 关闭驻车联锁 -> 允许点击持续前进
            self.window._find_child("parkInterlockBtn").setChecked(False)
            self.window._find_child("chassisFwdBtn").click()
            self.assertTrue(ctrl.chassis_worker.is_continuous_drive_active())
            self.assertTrue(ctrl.chassis_worker.session.snapshot()["moving"])

            # 3. Space / 全局急停按钮同时急停底盘、急停贯入/剪切(-100)并停采集
            self.window.eventFilter(
                self.window, QKeyEvent(QEvent.Type.KeyPress, Qt.Key.Key_Space, Qt.KeyboardModifier.NoModifier)
            )
            self.assertFalse(ctrl.chassis_worker.is_continuous_drive_active())
            self.assertFalse(ctrl.chassis_worker.session.snapshot()["moving"])
            self.assertFalse(self.window._find_child("penAcqBtn").isChecked())
            queued = []
            while not pen_worker._commands.empty():
                queued.append(pen_worker._commands.get_nowait())
            self.assertEqual(len(queued), 1)
            self.assertEqual(queued[0][0], -100)
            self.assertEqual(queued[0][2], "emergency_all")

            ctrl.pen_motor_worker = None

    def test_overload_xlsx_export_and_extension_tab(self) -> None:
        ctrl = self.window.controller
        pen_worker = PenMotorWorker("COM6")
        ctrl.pen_motor_worker = pen_worker

        force_spin = self.window._find_child("penForceLimitSpin")
        torque_spin = self.window._find_child("cutTorqueLimitSpin")
        self.assertAlmostEqual(force_spin.maximum(), 50.0, places=1)
        self.assertAlmostEqual(force_spin.value(), 50.0, places=1)
        self.assertAlmostEqual(torque_spin.maximum(), 2.00, places=2)
        self.assertAlmostEqual(torque_spin.value(), 2.00, places=2)
        self.assertAlmostEqual(ctrl.protection._force_limit, 50.0, places=2)
        self.assertAlmostEqual(ctrl.protection._torque_limit, 2.00, places=2)

        ctrl._set_pen_acq(True)
        ctrl._on_encoders_ready(2.5, 45.0)
        ctrl._on_sensor_data_ready(12.0, 0.5)
        # 未超默认 50.0 N / 2.00 N·m 不触发急停
        ctrl.protection.observe(49.5, 1.95)
        self.app.processEvents()
        self.assertTrue(pen_worker._commands.empty())

        # 超限触发 (默认 F 上限 50.0 N)
        ctrl.protection.observe(52.5, 0.5)
        self.app.processEvents()
        self.assertFalse(pen_worker._commands.empty())
        self.assertEqual(pen_worker._commands.get_nowait()[2], "pen_stop")

        # 验证 OverloadProtection 默认值与硬上限钳位 (50.0 N / 2.00 N·m)
        ctrl.protection.set_limits(999.0, 99.0)
        self.assertAlmostEqual(ctrl.protection._force_limit, 50.0, places=2)
        self.assertAlmostEqual(ctrl.protection._torque_limit, 2.00, places=2)
        clamped_prot = OverloadProtection(lambda _t: None, 200.0, 15.0)
        self.assertAlmostEqual(clamped_prot._force_limit, 50.0, places=2)
        self.assertAlmostEqual(clamped_prot._torque_limit, 2.00, places=2)
        default_prot = OverloadProtection(lambda _t: None)
        self.assertAlmostEqual(default_prot._force_limit, 50.0, places=2)
        self.assertAlmostEqual(default_prot._torque_limit, 2.00, places=2)
        ctrl.protection.reset_latches()
        ctrl.protection.observe(50.5, 2.05)
        self.app.processEvents()
        cmds = []
        while not pen_worker._commands.empty():
            cmds.append(pen_worker._commands.get_nowait()[2])
        self.assertEqual(cmds, ["pen_stop", "cut_stop"])

        out_file = os.path.join(self._tmpdir.name, "fusion_pen.xlsx")
        ctrl.save_pen_data(out_file)
        wb = load_workbook(out_file, read_only=True)
        rows = list(wb["data"].iter_rows(values_only=True))
        wb.close()
        self.assertEqual(rows[0], ("贯入电机位置/mm", "拉压力/n", "时间戳/ms"))
        self.assertEqual(len(rows), 2)

        ext_ctrl = QWidget()
        QVBoxLayout(ext_ctrl).addWidget(QLabel("融合扩展功能"))
        idx = self.window.register_extension_tab("自动试验", ext_ctrl)
        self.assertEqual(idx, 1)
        ctrl.pen_motor_worker = None

    def test_historical_serial_inventory_and_ini_memory(self) -> None:
        historical_ports = [
            SimpleNamespace(device="COM3", description="蓝牙链接上的标准串行 (COM3)", hwid="BTHENUM\\{00001101}_LOCAL", vid=None, pid=None, serial_number=None),
            SimpleNamespace(device="COM4", description="蓝牙链接上的标准串行 (COM4)", hwid="BTHENUM\\{00001101}_VID&0001027D", vid=None, pid=None, serial_number=None),
            SimpleNamespace(device="COM6", description="USB-Enhanced-SERIAL-A CH344 (COM6)", hwid="USB VID:PID=1A86:55D5 SER=0123456789 LOCATION=1-5.1:x.0", vid=0x1A86, pid=0x55D5, serial_number="0123456789"),
            SimpleNamespace(device="COM5", description="USB-Enhanced-SERIAL-B CH344 (COM5)", hwid="USB VID:PID=1A86:55D5 SER=0123456789 LOCATION=1-5.1:x.2", vid=0x1A86, pid=0x55D5, serial_number="0123456789"),
            SimpleNamespace(device="COM8", description="USB-Enhanced-SERIAL-C CH344 (COM8)", hwid="USB VID:PID=1A86:55D5 SER=0123456789 LOCATION=1-5.1:x.4", vid=0x1A86, pid=0x55D5, serial_number="0123456789"),
            SimpleNamespace(device="COM7", description="USB-Enhanced-SERIAL-D CH344 (COM7)", hwid="USB VID:PID=1A86:55D5 SER=0123456789 LOCATION=1-5.1:x.6", vid=0x1A86, pid=0x55D5, serial_number="0123456789"),
            SimpleNamespace(device="COM9", description="USB-Enhanced-SERIAL CH9102 (COM9)", hwid="USB VID:PID=1A86:55D4 SER=5A37020565 LOCATION=1-5.3:x.2", vid=0x1A86, pid=0x55D4, serial_number="5A37020565"),
        ]
        chassis = choose_chassis_port(historical_ports)
        pen = choose_pen_port(historical_ports, exclude_port=chassis or "")
        sensor = choose_sensor_port(historical_ports, exclude_ports=[chassis or "", pen or ""])
        self.assertEqual(chassis, "COM9")
        self.assertEqual(pen, "COM5")
        self.assertEqual(sensor, "COM8")

        # 蓝牙与普通 USB 共存时，绝不选蓝牙
        bt_only = [historical_ports[0], historical_ports[1]]
        self.assertIsNone(choose_chassis_port(bt_only))
        self.assertIsNone(choose_pen_port(bt_only))
        self.assertIsNone(choose_sensor_port(bt_only))

        # 记住用户手工选择的端口并在下次刷新优先恢复
        self.window.save_chassis_port("COM8", historical_ports[4].hwid)
        self.window.save_pen_port("COM7", historical_ports[5].hwid)
        self.window.save_sensor_port("COM6", historical_ports[2].hwid)
        with patch("main.serial.tools.list_ports.comports", return_value=historical_ports):
            self.window.controller.refresh_ports()
        self.assertEqual(self.window.selected_chassis_port(), "COM8")
        self.assertEqual(self.window.selected_pen_port(), "COM7")
        self.assertEqual(self.window.selected_sensor_port(), "COM6")

    def test_steering_wheel_kinematics_deadline_and_interlock(self) -> None:
        # 1. 汽车直觉运动学：D前进左打盘 Wz>0；R倒车左打盘 Wz<0（左轮慢右轮快，车尾向左倒）
        vx_d, wz_d = compute_wheel_velocity(-0.6, 0.0, GEAR_DRIVE, 0.02, 0.05)
        self.assertGreater(vx_d, 0.0)
        self.assertGreater(wz_d, 0.0)

        vx_r, wz_r = compute_wheel_velocity(-0.6, 0.0, GEAR_REVERSE, 0.02, 0.05)
        self.assertLess(vx_r, 0.0)
        self.assertLess(wz_r, 0.0)

        self.assertEqual(compute_wheel_velocity(0.03, 0.0, GEAR_SPIN, 0.02, 0.05), (0.0, 0.0))
        vx_s, wz_s = compute_wheel_velocity(0.8, 0.0, GEAR_SPIN, 0.02, 0.05)
        self.assertEqual(vx_s, 0.0)
        self.assertLess(wz_s, 0.0)

        vx_j, wz_j = compute_wheel_velocity(-0.7, -0.8, GEAR_JOYSTICK, 0.02, 0.05)
        self.assertLess(vx_j, 0.0)
        self.assertLess(wz_j, 0.0)

        # 2. ControlSession.update_target 在租约内刷新目标但不延长单次总时长 deadline
        now = [100.0]
        session = ControlSession(clock=lambda: now[0])
        session.set_enabled(True)
        self.assertTrue(session.start(0.01, 0.0, 2.0))
        deadline = session.deadline
        for step in range(10):
            now[0] += 0.15
            self.assertTrue(session.update_target(0.01, 0.02 if step % 2 == 0 else -0.02, duration=2.0))
            self.assertEqual(session.deadline, deadline)
        self.assertEqual(session.target, (0.01, -0.02))
        now[0] += 0.6  # 超过 2.0 s 总时长（同时测试 lease/deadline）
        self.assertFalse(session.update_target(0.01, 0.02, duration=2.0))
        self.assertEqual(session.target, (0.0, 0.0))

        # 3. 融合底盘方向盘驾驶 + 持续纯直线前后 + 停止/失焦/驻车联锁验证
        link = FakeSerial()
        link.receive_bytes.extend(_compact_frame())
        ctrl = self.window.controller
        pen_worker = PenMotorWorker("COM6")
        ctrl.pen_motor_worker = pen_worker
        try:
            with patch("main.serial.Serial", return_value=link):
                ctrl.connect_chassis("COM3")
                self._pump_until(
                    lambda: self.window.chassis_buttons[0].isEnabled()
                    and self.window.steering_wheel.isEnabled()
                    and ctrl.chassis_worker.session.snapshot()["sdo_frames"] >= 1
                )

                self.window.show()
                self.window.activateWindow()
                self.app.processEvents()
                self.window._find_child("chassisSpeedSpin").setValue(30.0)
                wheel = self.window.steering_wheel
                canvas = wheel.canvas

                # 滚轮事件必须被忽略
                canvas.wheelEvent(
                    QWheelEvent(
                        QPointF(canvas.width() / 2.0, canvas.height() / 2.0),
                        QPointF(0.0, 0.0),
                        QPoint(0, 120),
                        QPoint(0, 120),
                        Qt.MouseButton.NoButton,
                        Qt.KeyboardModifier.NoModifier,
                        Qt.ScrollPhase.NoScrollPhase,
                        False,
                    )
                )
                self.assertFalse(ctrl.chassis_worker.session.snapshot()["moving"])

                # R 倒车档拖动左侧 -> 方向盘介入，窗口失焦自动回中并停止
                wheel.set_gear(GEAR_REVERSE)
                drag_pt = QPoint(max(8, canvas.width() // 5), canvas.height() // 2)
                QTest.mousePress(canvas, Qt.MouseButton.LeftButton, Qt.KeyboardModifier.NoModifier, drag_pt)
                QTest.mouseMove(canvas, drag_pt)
                self.app.processEvents()
                snap_wheel = ctrl.chassis_worker.session.snapshot()
                self.assertTrue(snap_wheel["moving"])
                self.assertAlmostEqual(snap_wheel["target"][0], -0.030, places=3)
                self.assertNotEqual(snap_wheel["target"][1], 0.0)

                self.window.eventFilter(self.window, QEvent(QEvent.Type.WindowDeactivate))
                self.assertFalse(wheel.is_dragging)
                self.assertFalse(ctrl.chassis_worker.session.snapshot()["moving"])
                QTest.mouseRelease(canvas, Qt.MouseButton.LeftButton, Qt.KeyboardModifier.NoModifier, drag_pt)
                self.app.processEvents()

                # 原地旋转档拖经中心死区只停机不断开拖拽，再次偏离死区可平稳恢复
                wheel.set_gear(GEAR_SPIN)
                center_pt = QPoint(canvas.width() // 2, canvas.height() // 2)
                QTest.mousePress(canvas, Qt.MouseButton.LeftButton, Qt.KeyboardModifier.NoModifier, drag_pt)
                self.app.processEvents()
                self.assertTrue(ctrl.chassis_worker.session.snapshot()["moving"])
                self.assertNotEqual(ctrl.chassis_worker.session.snapshot()["target"][1], 0.0)
                QTest.mouseMove(canvas, center_pt)
                self.app.processEvents()
                self.assertTrue(wheel.is_dragging)
                self.assertFalse(ctrl._steering_hold_expired)
                self.assertFalse(ctrl.chassis_worker.session.snapshot()["moving"])
                QTest.mouseMove(canvas, drag_pt)
                self.app.processEvents()
                self.assertTrue(ctrl.chassis_worker.session.snapshot()["moving"])
                self.assertNotEqual(ctrl.chassis_worker.session.snapshot()["target"][1], 0.0)
                self.window.eventFilter(self.window, QEvent(QEvent.Type.WindowDeactivate))
                self.assertFalse(wheel.is_dragging)
                self.assertFalse(ctrl.chassis_worker.session.snapshot()["moving"])
                QTest.mouseRelease(canvas, Qt.MouseButton.LeftButton, Qt.KeyboardModifier.NoModifier, drag_pt)
                self.app.processEvents()

                # 持续后退严格纯直线 (Wz == 0.0)，并在串口步进中自动续租不中断
                self.window._find_child("chassisBwdBtn").click()
                self.assertTrue(ctrl.chassis_worker.is_continuous_drive_active())
                snap_cont = ctrl.chassis_worker.session.snapshot()
                self.assertTrue(snap_cont["moving"])
                self.assertAlmostEqual(snap_cont["target"][0], -0.030, places=3)
                self.assertEqual(snap_cont["target"][1], 0.0)
                first_deadline = ctrl.chassis_worker.session.deadline
                ctrl.chassis_worker._step_continuous_drive(first_deadline + 1.0)
                self.assertTrue(ctrl.chassis_worker.is_continuous_drive_active())

                # 方向盘拖动可抢占持续直行，停止按钮可彻底停稳
                QTest.mousePress(canvas, Qt.MouseButton.LeftButton, Qt.KeyboardModifier.NoModifier, drag_pt)
                self.app.processEvents()
                self.assertFalse(ctrl.chassis_worker.is_continuous_drive_active())
                self.window._find_child("chassisStopBtn").click()
                self.assertFalse(wheel.is_dragging)
                self.assertFalse(ctrl.chassis_worker.session.snapshot()["moving"])

                # 驻车联锁开启 + 贯入采集中 -> 方向盘、持续直行和定距均被拦截
                self.window.set_pen_acq_checked(True)
                self.window._find_child("chassisFwdBtn").click()
                self.assertFalse(ctrl.chassis_worker.is_continuous_drive_active())
                self.assertFalse(ctrl.chassis_worker.session.snapshot()["moving"])
                QTest.mousePress(canvas, Qt.MouseButton.LeftButton, Qt.KeyboardModifier.NoModifier, drag_pt)
                self.assertFalse(wheel.is_dragging)
                self.assertFalse(ctrl.chassis_worker.session.snapshot()["moving"])
                self.assertFalse(ctrl.start_chassis_distance_move(50.0, 25.0))
                self.assertFalse(ctrl.chassis_worker.is_distance_move_active())
        finally:
            ctrl.pen_motor_worker = None

    def test_chassis_linear_only_layout_no_rotation_and_standalone_wheel(self) -> None:
        from chassis_control_gui import ControlWindow

        def assert_left_wheel_right_cross(root, wheel_w, fwd, bwd, left, right, stop) -> None:
            def rect_in_root(widget):
                top_left = widget.mapTo(root, QPoint(0, 0))
                return (
                    top_left.x(),
                    top_left.y(),
                    top_left.x() + widget.width(),
                    top_left.y() + widget.height(),
                    top_left.x() + widget.width() / 2.0,
                    top_left.y() + widget.height() / 2.0,
                )

            w_x0, _, w_x1, _, _, _ = rect_in_root(wheel_w)
            f_x0, f_y0, _, _, f_cx, _ = rect_in_root(fwd)
            b_x0, b_y0, _, _, b_cx, _ = rect_in_root(bwd)
            l_x0, l_y0, _, _, _, l_cy = rect_in_root(left)
            r_x0, r_y0, _, _, _, r_cy = rect_in_root(right)
            s_x0, s_y0, _, _, s_cx, s_cy = rect_in_root(stop)

            self.assertLess(w_x0, l_x0)
            self.assertLessEqual(w_x1, l_x0 + 2)
            self.assertLess(f_y0, s_y0)
            self.assertLess(s_y0, b_y0)
            self.assertLessEqual(abs(f_cx - s_cx), 4.0)
            self.assertLessEqual(abs(b_cx - s_cx), 4.0)
            self.assertLess(l_x0, s_x0)
            self.assertLess(s_x0, r_x0)
            self.assertLessEqual(abs(l_cy - s_cy), 4.0)
            self.assertLessEqual(abs(r_cy - s_cy), 4.0)

        # 融合主控保留方向盘（左）+ 3x2 直线控车区（右：定距前进/后退、持续前进/后退、停止/清零），无旧十字左右旋转键
        self.assertTrue(hasattr(self.window, "steering_wheel"))
        for removed in ("chassisTurnSpin", "chassisTurnLabel", "chassisLeftBtn", "chassisRightBtn"):
            self.assertIsNone(self.window._find_child(removed), f"旋转控件 {removed} 应已删除")
        for required in (
            "chassisSpeedSpin",
            "chassisDistSpin",
            "chassisDriveClickBtn",
            "chassisDriveHoldBtn",
            "chassisFwdDistBtn",
            "chassisBwdDistBtn",
            "chassisZeroOdomBtn",
            "chassisFwdBtn",
            "chassisStopBtn",
            "chassisBwdBtn",
            "chassisOdomLabel",
            "chassisMoveProgressBar",
            "resetLayoutBtn",
        ):
            self.assertIsNotNone(self.window._find_child(required))
        self.assertEqual(self.window._find_child("chassisDriveClickBtn").text(), "点击持续")
        self.assertEqual(self.window._find_child("chassisDriveHoldBtn").text(), "长按运行")
        self.assertEqual(self.window._find_child("chassisFwdBtn").text(), "持续前进")
        self.assertEqual(self.window._find_child("chassisBwdBtn").text(), "持续后退")

        def _box(root, w):
            tl = w.mapTo(root, QPoint(0, 0))
            return tl.x(), tl.y(), tl.x() + w.width(), tl.y() + w.height()

        for width, height in ((1280, 760), (1536, 864), (1920, 1080)):
            self.window.resize(width, height)
            self.window.show()
            self.app.processEvents()
            scroll = self.window._find_child("controlScrollArea")
            scroll_widget = self.window._find_child("controlScrollWidget")
            self.assertLessEqual(
                scroll_widget.minimumSizeHint().width(),
                scroll.viewport().width() + 4,
            )
            self.assertEqual(scroll.horizontalScrollBar().maximum(), 0)
            for grp_name in ("chassisGroup", "penGroup", "cutGroup"):
                grp = self.window._find_child(grp_name)
                for b in grp.findChildren(QPushButton):
                    if b.isVisible():
                        self.assertLessEqual(
                            b.mapTo(scroll.viewport(), b.rect().bottomRight()).x(),
                            scroll.viewport().width() + 1,
                            f"{width}x{height} {grp_name}.{b.objectName()} 超出左栏可视区右边界",
                        )
            chassis_grp = self.window._find_child("chassisGroup")
            wheel_box = _box(chassis_grp, self.window.steering_wheel)
            pad_box = _box(chassis_grp, self.window._find_child("chassisLinearPadWidget"))
            self.assertLessEqual(wheel_box[2], pad_box[0] + 4)
            self.assertGreaterEqual(self.window.steering_wheel.width(), 140)

            b_mc = _box(chassis_grp, self.window._find_child("chassisDriveClickBtn"))
            b_mh = _box(chassis_grp, self.window._find_child("chassisDriveHoldBtn"))
            b_fd = _box(chassis_grp, self.window._find_child("chassisFwdDistBtn"))
            b_bd = _box(chassis_grp, self.window._find_child("chassisBwdDistBtn"))
            b_fc = _box(chassis_grp, self.window._find_child("chassisFwdBtn"))
            b_bc = _box(chassis_grp, self.window._find_child("chassisBwdBtn"))
            b_st = _box(chassis_grp, self.window._find_child("chassisStopBtn"))
            b_zr = _box(chassis_grp, self.window._find_child("chassisZeroOdomBtn"))
            self.assertLess(b_mc[0], b_mh[0])
            self.assertLess(b_fd[0], b_bd[0])
            self.assertLess(b_fc[0], b_bc[0])
            self.assertLess(b_st[0], b_zr[0])
            self.assertLess(b_mc[1], b_fd[1])
            self.assertLess(b_fd[1], b_fc[1])
            self.assertLess(b_fc[1], b_st[1])

            for btn in list(chassis_grp.findChildren(QPushButton)) + [self.window._find_child("resetLayoutBtn")]:
                if btn.isVisible() and btn.text():
                    btn_fm = QFontMetrics(btn.font())
                    self.assertGreaterEqual(btn.width(), btn_fm.horizontalAdvance(btn.text()) + 4)

        with patch("chassis_control_gui.comports", return_value=[]):
            standalone = ControlWindow()
        try:
            standalone.resize(1040, 850)
            standalone.show()
            self.app.processEvents()
            fwd, left, right, bwd = standalone.buttons
            assert_left_wheel_right_cross(
                standalone,
                standalone.steering_wheel,
                fwd,
                bwd,
                left,
                right,
                standalone.stop_button,
            )
        finally:
            standalone.close()
            self.app.processEvents()

    def test_sensor_mode_switch_conflict_and_rs485_polling(self) -> None:
        ctrl = self.window.controller
        # 1. 模式切换与 INI 持久化
        self.assertEqual(self.window.selected_sensor_mode(), SENSOR_MODE_RS485)
        self.window._find_child("sensorModeDaqBtn").click()
        self.app.processEvents()
        self.assertEqual(self.window.selected_sensor_mode(), SENSOR_MODE_DAQ)
        self.assertTrue(self.window._find_child("sensorPortCombo").isHidden())
        self.assertFalse(self.window._find_child("sensorDeviceName").isHidden())

        window2 = FusionMainWindow(settings_path=self.ini_path)
        self.assertEqual(window2.selected_sensor_mode(), SENSOR_MODE_DAQ)
        window2.close()

        self.window._find_child("sensorModeRs485Btn").click()
        self.app.processEvents()
        self.assertEqual(self.window.selected_sensor_mode(), SENSOR_MODE_RS485)
        self.assertFalse(self.window._find_child("sensorPortCombo").isHidden())
        self.assertTrue(self.window._find_child("sensorDeviceName").isHidden())

        # 2. 与机构串口、底盘串口冲突拦截
        pen_worker = PenMotorWorker("COM6")
        ctrl.pen_motor_worker = pen_worker
        ctrl.connect_sensor(port="COM6", mode=SENSOR_MODE_RS485)
        self.assertIsNone(ctrl.sensor_worker)
        self.assertIn("串口冲突", self.window.statusBar().currentMessage())
        ctrl.pen_motor_worker = None

        # 3. 虚拟 RS485 传感器线程采样、非阻塞清零与超限联锁急停
        class _FakeRs485Comm:
            def __init__(self, port: str, slave_address: int = 1) -> None:
                self.port = port
                self.slave_address = slave_address
                self.writes: list[tuple[int, list[int]]] = []
                self.closed = False

            def read_registers(self, address: int, count: int, functioncode: int = 3):
                f_hi, f_lo = struct.unpack(">HH", struct.pack(">i", 10400))  # 52.0 N (>50.0 N 默认上限触发超限)
                t_hi, t_lo = struct.unpack(">HH", struct.pack(">i", 100))    # 0.5 N·m
                return [f_hi, f_lo, t_hi, t_lo]

            def write_registers(self, address: int, values):
                self.writes.append((address, list(values)))

            def close(self) -> None:
                self.closed = True

        created: list[_FakeRs485Comm] = []

        def _make_comm(port: str, slave_address: int = 1):
            c = _FakeRs485Comm(port, slave_address)
            created.append(c)
            return c

        ctrl.pen_motor_worker = pen_worker
        with patch("main.SensorCommunication", side_effect=_make_comm):
            ctrl.connect_sensor(port="COM8", mode=SENSOR_MODE_RS485)
            self._pump_until(
                lambda: ctrl.sensor_worker is not None
                and self.window._sensor_connected
                and self.window._find_child("forceVal").text() != "--"
            )
            ctrl.zero_force()
            ctrl.zero_torque()
            self._pump_until(lambda: bool(created) and len(created[0].writes) >= 2)
            self.assertEqual(created[0].writes[:2], [(0x005E, [0x0001]), (0x005E, [0x0002])])
            # 52.0 N 已超过默认 50.0 N 上限 -> 采集线程自动向机构下发 pen_stop
            self.assertFalse(pen_worker._commands.empty())
            self.assertEqual(pen_worker._commands.get_nowait()[2], "pen_stop")

            ctrl.disconnect_sensor()
            self._pump_until(lambda: ctrl.sensor_worker is None)
        self.assertTrue(created[0].closed)
        ctrl.pen_motor_worker = None

    def test_option_a_centered_vision_left_log_right_vertical_curves_and_bottom_sdo(self) -> None:
        vp = self.window.vision_panel
        left_col = self.window._find_child("controlScrollArea")
        log_grp = self.window._find_child("logGroup")
        right_panel = self.window._find_child("rightTelemetryPanel")
        monitor_box = self.window._find_child("monitorGroup")
        vision_box = self.window._find_child("visionGroup")
        rock_grp = self.window._find_child("rockResultGroup")
        curves_frame = self.window._find_child("curvesPanelFrame")
        pen_plot_grp = self.window._find_child("penPlotGroup")
        cut_plot_grp = self.window._find_child("cutPlotGroup")
        sensor_plot_grp = self.window._find_child("sensorPlotGroup")
        sdo_grp = self.window._find_child("sdoMonitorGroup")

        for width, height in ((1920, 1080), (1680, 960), (1536, 864), (1280, 760)):
            self.window.resize(width, height)
            self.window.show()
            self.app.processEvents()
            self.app.processEvents()

            # 1. 左侧：控制区在上、运行日志与安全提示在下，且严格位于右工作区左侧
            lx = left_col.mapTo(self.window, QPoint(0, 0)).x()
            ly = left_col.mapTo(self.window, QPoint(0, 0)).y()
            log_x = log_grp.mapTo(self.window, QPoint(0, 0)).x()
            log_y = log_grp.mapTo(self.window, QPoint(0, 0)).y()
            rx = right_panel.mapTo(self.window, QPoint(0, 0)).x()
            self.assertLessEqual(ly + left_col.height(), log_y + 8)
            self.assertLessEqual(abs(log_x - lx), 8)
            self.assertLess(lx + left_col.width(), rx + 8)
            self.assertLess(log_x + log_grp.width(), rx + 8)

            # 2. 中栏：上实时物理量+IMU -> 中 D455F 单分割 16:9 流 -> 下识别结果表
            mx = monitor_box.mapTo(self.window, QPoint(0, 0)).x()
            my = monitor_box.mapTo(self.window, QPoint(0, 0)).y()
            vx = vision_box.mapTo(self.window, QPoint(0, 0)).x()
            vy = vision_box.mapTo(self.window, QPoint(0, 0)).y()
            rkx = rock_grp.mapTo(self.window, QPoint(0, 0)).x()
            rky = rock_grp.mapTo(self.window, QPoint(0, 0)).y()
            self.assertLessEqual(my + monitor_box.height(), vy + 8)
            self.assertLessEqual(vy + vision_box.height(), rky + 8)
            self.assertLessEqual(abs(mx - vx), 8)
            self.assertLessEqual(abs(vx - rkx), 8)

            # D455F 默认仅显示右侧分割与三维尺寸视图，隐藏原始 RGB 预览，直接允许分割画面框选 ROI
            self.assertEqual(vp.view_mode(), "seg")
            self.assertTrue(vp.rgb_view.isHidden())
            self.assertTrue(vp.result_view.isVisible())
            self.assertTrue(vp.result_view.allow_roi)
            rect = vp.result_view.viewport_rect()
            self.assertGreater(rect.width(), 100.0)
            self.assertAlmostEqual(rect.width() / rect.height(), 16.0 / 9.0, delta=0.03)

            # 3. 右栏：位于中栏右侧，启动默认上下排列贯入+剪切双曲线，50 Hz 波形默认隐藏
            cx = curves_frame.mapTo(self.window, QPoint(0, 0)).x()
            cy = curves_frame.mapTo(self.window, QPoint(0, 0)).y()
            self.assertLessEqual(vx + vision_box.width(), cx + 8)
            self.assertTrue(pen_plot_grp.isVisible())
            self.assertTrue(cut_plot_grp.isVisible())
            self.assertFalse(sensor_plot_grp.isVisible())
            self.assertTrue(self.window._find_child("plotCoopPageBtn").isChecked())
            pen_x = pen_plot_grp.mapTo(self.window, QPoint(0, 0)).x()
            pen_y = pen_plot_grp.mapTo(self.window, QPoint(0, 0)).y()
            cut_x = cut_plot_grp.mapTo(self.window, QPoint(0, 0)).x()
            cut_y = cut_plot_grp.mapTo(self.window, QPoint(0, 0)).y()
            self.assertLessEqual(pen_y + pen_plot_grp.height(), cut_y + 10)
            self.assertLessEqual(abs(pen_x - cut_x), 8)

            # 4. 底部：底盘四轮 SDO 位于最下面，跨越中+右工作区宽度
            sdo_x = sdo_grp.mapTo(self.window, QPoint(0, 0)).x()
            sdo_y = sdo_grp.mapTo(self.window, QPoint(0, 0)).y()
            self.assertLessEqual(rky + rock_grp.height(), sdo_y + 10)
            self.assertLessEqual(cy + curves_frame.height(), sdo_y + 10)
            self.assertLessEqual(abs(sdo_x - mx), 10)

            if width >= 1536:
                for tbl in (vp.rock_table, self.window.motor_table):
                    hdr = tbl.horizontalHeader()
                    hdr_fm = QFontMetrics(hdr.font())
                    for col in range(tbl.columnCount()):
                        item = tbl.horizontalHeaderItem(col)
                        if item is None:
                            continue
                        need_w = max(hdr_fm.horizontalAdvance(ln) for ln in item.text().splitlines()) + 4
                        self.assertGreaterEqual(
                            tbl.columnWidth(col),
                            need_w,
                            f"{width}x{height} {tbl.objectName()} 列 {col}({item.text()!r}) 被裁切",
                        )
                for area_name in ("topHeaderFrame", "monitorGroup", "visionGroup"):
                    area = self.window._find_child(area_name)
                    for btn in area.findChildren(QPushButton):
                        if not btn.isVisible() or not btn.text():
                            continue
                        btn_fm = QFontMetrics(btn.font())
                        self.assertGreaterEqual(
                            btn.width(),
                            btn_fm.horizontalAdvance(btn.text()) + 4,
                            f"{width}x{height} {area_name} 按钮 {btn.objectName()}({btn.text()}) 被裁切",
                        )

            if (width, height) == (1920, 1080):
                self.assertGreaterEqual(vision_box.width(), 760)
                self.assertGreaterEqual(vision_box.height(), 450)
                self.assertGreaterEqual(rect.height(), 360.0)
                self.assertGreaterEqual(log_grp.height(), 200)
                self.assertGreaterEqual(sdo_grp.width(), 1350)
                self.assertGreaterEqual(self.window.motor_table.columnWidth(2), 100)
                self.assertGreaterEqual(
                    self.window._find_child("chassisPortCombo").width(), 150
                )
                self.assertGreaterEqual(
                    self.window._find_child("penPortCombo").width(), 150
                )
                self.assertGreaterEqual(
                    self.window._find_child("sensorPortCombo").width(), 150
                )
            elif (width, height) == (1280, 760):
                self.assertLessEqual(
                    self.window._find_child("topHeaderFrame").minimumSizeHint().width(),
                    1280,
                )
                self.assertLessEqual(
                    right_panel.minimumSizeHint().width(),
                    right_panel.width() + 4,
                )

        # 贯入+剪切 -> 50 Hz 波形 -> 三图同屏(上中下纵向) -> 恢复贯入+剪切 切换
        self.window.resize(1920, 1080)
        self.app.processEvents()
        self.window._find_child("plotSensorPageBtn").click()
        self.app.processEvents()
        self.assertFalse(pen_plot_grp.isVisible())
        self.assertFalse(cut_plot_grp.isVisible())
        self.assertTrue(sensor_plot_grp.isVisible())

        self.window._find_child("plotAllCurvesBtn").click()
        self.app.processEvents()
        self.assertTrue(pen_plot_grp.isVisible())
        self.assertTrue(cut_plot_grp.isVisible())
        self.assertTrue(sensor_plot_grp.isVisible())
        py_all = pen_plot_grp.mapTo(self.window, QPoint(0, 0)).y()
        cy_all = cut_plot_grp.mapTo(self.window, QPoint(0, 0)).y()
        sy_all = sensor_plot_grp.mapTo(self.window, QPoint(0, 0)).y()
        self.assertLess(py_all, cy_all)
        self.assertLess(cy_all, sy_all)

        self.window._find_child("plotCoopPageBtn").click()
        self.app.processEvents()
        self.assertTrue(pen_plot_grp.isVisible())
        self.assertTrue(cut_plot_grp.isVisible())
        self.assertFalse(sensor_plot_grp.isVisible())

        # 底部 24B 帧 / 扩展 SDO 页签切换与收起/展开底盘区
        self.window._find_child("plotDiagPageBtn").click()
        self.app.processEvents()
        self.assertTrue(self.window._find_child("chassisDetailGroup").isVisible())
        self.assertTrue(self.window.sdo_extra_table.isVisible())
        self.window._find_child("bottomSdoPageBtn").click()
        self.app.processEvents()
        toggle_sdo = self.window._find_child("toggleSdoTableBtn")
        toggle_sdo.click()
        self.app.processEvents()
        self.assertFalse(self.window._find_child("bottomStackedWidget").isVisible())
        toggle_sdo.click()
        self.app.processEvents()
        self.assertTrue(self.window._find_child("bottomStackedWidget").isVisible())

        # 分割单视图直接框选基准 ROI 与 INI 重载保持单分割视图
        captured_rois: list[object] = []
        vp.roi_selected.connect(captured_rois.append)
        vp._on_select_roi_clicked()
        self.assertTrue(vp.result_view.selecting)
        self.assertTrue(vp.rgb_view.isHidden())
        vp.result_view.selected.emit((10, 20, 100, 120))
        self.assertEqual(captured_rois, [(10, 20, 100, 120)])

        vp.set_view_mode("dual")
        self.assertEqual(vp.view_mode(), "dual")
        vp.set_view_mode("rgb")
        self.assertEqual(vp.view_mode(), "rgb")
        vp.set_view_mode("seg")
        self.assertEqual(vp.view_mode(), "seg")

        vp.near_check.setChecked(True)
        vp.conf_spin.setValue(0.65)
        vp.link_context_check.setChecked(True)
        self.window.close()

        # 即便 INI 曾保存旧版 dual 模式，重载仍固定保持“仅分割大图”单视图
        self.window._settings.setValue("vision/view_mode", "dual")
        self.window._settings.sync()
        window2 = FusionMainWindow(settings_path=self.ini_path)
        self.assertEqual(window2.vision_panel.view_mode(), "seg")
        self.assertTrue(window2.vision_panel.rgb_view.isHidden())
        self.assertTrue(window2.vision_panel.near_check.isChecked())
        self.assertAlmostEqual(window2.vision_panel.conf_spin.value(), 0.65, places=2)
        self.assertTrue(window2.vision_panel.link_context_check.isChecked())
        window2.close()

    def test_vision_f8_linked_rover_snapshot_and_space_estop_isolation(self) -> None:
        from vision_bridge import VisionBridgeController

        class _FakeLatestBuffer:
            def __init__(self) -> None:
                self.value = None

            def read(self):
                return self.value

        class _FakeSession:
            def __init__(self, config: dict) -> None:
                self.config = dict(config)
                self.events = __import__("queue").SimpleQueue()
                self.stop_requested = threading.Event()
                self.closed = threading.Event()
                self.camera = SimpleNamespace(latest=_FakeLatestBuffer())
                self.camera_config = {"name": "Fake D455F"}
                self.model_info = {"weights": config["model"], "execution_device": "cuda:0"}
                self.error = None
                self.roi_calls: list[object] = []
                self._frame = None
                self.started = False

            def start(self) -> None:
                self.started = True
                self.events.put(
                    (
                        "started",
                        {
                            "camera": {"name": "Fake D455F"},
                            "model": {"execution_device": "cuda:0"},
                        },
                    )
                )

            def stop(self) -> None:
                self.stop_requested.set()
                self.closed.set()

            def set_reference_roi(self, roi) -> None:
                self.roi_calls.append(roi)

            def read(self):
                return self._frame

            def statistics(self, seconds: int = 2) -> dict:
                return {"source": {"rgb": {"fps": 30.0}}, "inference_fps": 9.1}

        class _FakeWriter:
            def __init__(self, events) -> None:
                self.events = events
                self.closed = threading.Event()
                self.submissions: list[dict] = []

            def submit(self, root, frame, camera_config, model_info, config) -> None:
                sample_dir = Path(root) / "samples" / f"sample_{len(self.submissions) + 1:04d}"
                sample_dir.mkdir(parents=True, exist_ok=True)
                self.submissions.append(
                    {
                        "root": str(root),
                        "sequence": frame.sequence,
                        "config": dict(config),
                        "sample_dir": str(sample_dir),
                    }
                )
                self.events.put(("saved", str(sample_dir)))

            def close(self) -> None:
                self.closed.set()

        sessions: list[_FakeSession] = []
        writers: list[_FakeWriter] = []
        ctrl = self.window.controller
        vc = ctrl.vision_controller
        vc._session_factory = lambda cfg: sessions.append(_FakeSession(cfg)) or sessions[-1]
        vc._writer_factory = lambda ev: writers.append(_FakeWriter(ev)) or writers[-1]
        vp = self.window.vision_panel

        out_root = Path(self._tmpdir.name) / "vision_out"
        vp.output_edit.setText(str(out_root))
        vp.near_check.setChecked(True)
        vp.link_context_check.setChecked(True)

        # 挂载底盘与贯入状态，检验联动快照＋急停互斥
        link = FakeSerial()
        link.receive_bytes.extend(_compact_frame())
        pen_worker = PenMotorWorker("COM6")
        ctrl.pen_motor_worker = pen_worker
        try:
            with patch("main.serial.Serial", return_value=link):
                ctrl.connect_chassis("COM3")
                self._pump_until(
                    lambda: self.window.chassis_buttons[0].isEnabled()
                    and ctrl.chassis_worker.session.snapshot()["sdo_frames"] >= 1
                )
                ctrl._on_encoders_ready(14.25, 36.5)
                ctrl._on_sensor_data_ready(22.4, 1.35)

                # 启动视觉并注入一帧模拟识别结果
                ctrl.toggle_vision()
                self._pump_until(lambda: bool(sessions) and sessions[0].started)
                sess = sessions[0]
                rgb = np.zeros((720, 1280, 3), dtype=np.uint8)
                overlay = np.full((720, 1280, 3), 24, dtype=np.uint8)
                sess.camera.latest.value = (12, rgb, time.perf_counter())
                sess._frame = SimpleNamespace(
                    sequence=12,
                    rgb=rgb,
                    depth=np.zeros((720, 1280), dtype=np.uint16),
                    overlay=overlay,
                    masks=np.zeros((2, 720, 1280), dtype=bool),
                    instances=[
                        {
                            "display_id": 1,
                            "class_name": "rock",
                            "confidence": 0.93,
                            "length_mm": 52.1,
                            "width_mm": 41.0,
                            "height_mm": 37.8,
                            "surface_area_cm2": 43.2,
                            "depth_coverage_percent": 81.5,
                            "dimension_status": "ok",
                            "axis_status": {},
                        },
                        {
                            "display_id": 2,
                            "class_name": "rock",
                            "confidence": 0.77,
                            "length_mm": 30.4,
                            "width_mm": 22.8,
                            "height_mm": None,
                            "surface_area_cm2": 11.2,
                            "depth_coverage_percent": 26.0,
                            "dimension_status": "estimated",
                            "axis_status": {"length": "estimated", "width": "estimated"},
                        },
                    ],
                    reference={"rms_mm": 1.35, "inlier_fraction": 0.88},
                    pair_info={"status": "ok", "depth_minus_rgb_ms": 1.8},
                    arrival=time.perf_counter(),
                    finished=time.perf_counter(),
                )
                self._pump_until(lambda: vp.rock_table.rowCount() == 2 and vp.save_btn.isEnabled())
                self.assertEqual(vp.rock_table.item(0, 3).text(), "52.1")
                self.assertEqual(vp.rock_table.item(1, 3).text(), "≈30.4")
                self.assertEqual(vp.rock_table.item(1, 5).text(), "—")

                # ROI 选择透传给 session
                vp.roi_selected.emit((10, 20, 110, 120))
                self.assertEqual(sess.roi_calls[-1], (10, 20, 110, 120))

                # 模拟按 F8（或等效触发窗口存图快捷键）保存点云与车姿/力学联动快照，不得引发急停
                self.window.show()
                self.app.processEvents()
                self.window._vision_save_shortcut.activated.emit()
                self._pump_until(lambda: len(writers[0].submissions) == 1)
                sub = writers[0].submissions[0]
                self.assertIn("rover_context", sub["config"])
                self.assertAlmostEqual(sub["config"]["rover_context"]["penetrometer"]["pen_position_mm"], 14.25)
                self.assertAlmostEqual(sub["config"]["rover_context"]["sensor"]["force_n"], 22.4)

                sidecar = out_root / "rover_snapshots" / "sample_0001_rover_context.json"
                self._pump_until(lambda: sidecar.is_file())
                payload = json.loads(sidecar.read_text(encoding="utf-8"))
                self.assertEqual(payload["sequence"], 12)
                self.assertEqual(len(payload["instances_summary"]), 2)
                self.assertAlmostEqual(payload["rover_context"]["sensor"]["peak_abs_torque_nm"], 1.35)
                self.assertTrue(pen_worker._commands.empty())

                # 按 Space 只触发全局急停，不触发视觉存图，也不强制关闭视觉识别会话
                self.window._find_child("chassisSpeedSpin").setValue(20.0)
                self.window._find_child("chassisFwdBtn").click()
                self.assertTrue(ctrl.chassis_worker.is_continuous_drive_active())
                self.assertTrue(ctrl.chassis_worker.session.snapshot()["moving"])
                self.window.eventFilter(
                    self.window,
                    QKeyEvent(QEvent.Type.KeyPress, Qt.Key.Key_Space, Qt.KeyboardModifier.NoModifier),
                )
                self.app.processEvents()
                self.assertFalse(ctrl.chassis_worker.is_continuous_drive_active())
                self.assertFalse(ctrl.chassis_worker.session.snapshot()["moving"])
                self.assertEqual(ctrl.pen_motor_worker._commands.get_nowait()[2], "emergency_all")
                self.assertEqual(len(writers[0].submissions), 1)
                self.assertTrue(vc.is_running)

                # 安全停止释放
                vc.request_shutdown()
                self._pump_until(lambda: not vc.is_busy())
                self.assertTrue(sess.stop_requested.is_set())
                self.assertTrue(writers[0].closed.is_set())
        finally:
            ctrl.pen_motor_worker = None

    def test_d455f_imu_worker_readouts_f8_snapshot_and_shutdown(self) -> None:
        from d455f_imu import compute_d455f_attitude_deg

        # 1. D455F 光学坐标系 (+X右/+Y下/+Z前) 姿态角解算验证
        p0, r0 = compute_d455f_attitude_deg(0.0, -9.81, 0.0)
        self.assertAlmostEqual(p0, 0.0, places=3)
        self.assertAlmostEqual(r0, 0.0, places=3)
        p_up, r_right = compute_d455f_attitude_deg(9.81 * 0.5, -9.81 * 0.8660254, 0.0)
        self.assertAlmostEqual(p_up, 0.0, places=2)
        self.assertAlmostEqual(r_right, 30.0, delta=0.2)

        class _FakeImuBackend:
            def __init__(self) -> None:
                self.opened = False
                self.closed = False
                self._tick = 0

            def open(self, serial: str = "") -> str:
                self.opened = True
                return "Fake RealSense D455F IMU (100/200Hz)"

            def poll_samples(self, max_frames: int = 64):
                self._tick += 1
                return [
                    ("accel", 0.12, -9.78, 0.45),
                    ("gyro", 0.004, -0.002, 0.011),
                ]

            def close(self) -> None:
                self.closed = True

        backends: list[_FakeImuBackend] = []

        def _make_backend():
            b = _FakeImuBackend()
            backends.append(b)
            return b

        ctrl = self.window.controller
        ctrl.connect_imu(backend_factory=_make_backend)
        self._pump_until(
            lambda: self.window._imu_connected
            and self.window._find_child("imuAccelVal").text() != "--"
        )

        self.assertTrue(backends and backends[0].opened)
        self.assertEqual(self.window._find_child("imuConnectBtn").text(), "断IMU")
        self.assertIn("X", self.window._find_child("imuAccelVal").text())
        self.assertIn("X", self.window._find_child("imuGyroVal").text())
        self.assertIn("P", self.window._find_child("imuAttitudeVal").text())
        self.assertIn("Hz", self.window._find_child("imuAttitudeVal").text())

        snap = ctrl.collect_rover_context_snapshot()
        self.assertTrue(snap["d455f_imu"]["connected"])
        self.assertAlmostEqual(snap["d455f_imu"]["accel_m_s2"][1], -9.78, places=2)
        self.assertAlmostEqual(snap["d455f_imu"]["gyro_rad_s"][2], 0.011, places=3)

        self.assertTrue(ctrl.has_active_workers())
        ctrl.disconnect_imu()
        self._pump_until(lambda: ctrl.imu_worker is None and not self.window._imu_connected)
        self.assertTrue(backends[0].closed)
        self.assertEqual(self.window._find_child("imuConnectBtn").text(), "连IMU")
        self.assertEqual(self.window._find_child("imuAccelVal").text(), "--")
        self.assertEqual(self.window._find_child("imuGyroVal").text(), "--")
        self.assertEqual(self.window._find_child("imuAttitudeVal").text(), "--")

    def test_pen_drive_tuning_drawer_worker_sync_and_high_speed_log(self) -> None:
        ctrl = self.window.controller
        pen_worker = PenMotorWorker("COM6")
        ctrl.pen_motor_worker = pen_worker
        try:
            drawer = self.window._find_child("penDriveDrawer")
            toggle = self.window._find_child("penDriveToggleBtn")
            hint = self.window._find_child("penDriveHintLabel")
            self.assertFalse(toggle.isChecked())
            self.assertTrue(drawer.isHidden())

            # 展开抽屉并在紧凑与全高清分辨率验证左栏零水平溢出
            toggle.click()
            self.app.processEvents()
            self.assertTrue(toggle.isChecked())
            self.assertEqual(toggle.text(), "驱动调优 ▲")
            self.assertFalse(drawer.isHidden())
            for width, height in ((1280, 760), (1920, 1080)):
                self.window.resize(width, height)
                self.window.show()
                self.app.processEvents()
                self.assertTrue(drawer.isVisible())
                scroll = self.window._find_child("controlScrollArea")
                scroll_widget = self.window._find_child("controlScrollWidget")
                self.assertLessEqual(
                    scroll_widget.minimumSizeHint().width(),
                    scroll.viewport().width() + 4,
                    f"{width}x{height} 展开驱动调优后融合左栏出现水平溢出",
                )

            combo = self.window._find_child("penSubdivCombo")
            combo.setCurrentIndex(combo.findData(5000))
            self.window._find_child("penCurrentSpin").setValue(1500)
            self.window._find_child("penStartSpeedSpin").setValue(40)
            self.window._find_child("penAccTimeSpin").setValue(300)
            self.window._find_child("penDecTimeSpin").setValue(250)
            self.window._find_child("penSettleMsSpin").setValue(350)
            self.app.processEvents()

            queued = []
            while not pen_worker._commands.empty():
                queued.append(pen_worker._commands.get_nowait())
            cfg_cmds = [item for item in queued if item[2] == "pen_set_drive_config"]
            self.assertTrue(cfg_cmds)
            self.assertEqual(
                cfg_cmds[-1][3][0],
                {
                    "current_ma": 1500,
                    "subdivision": 5000,
                    "start_speed": 40,
                    "acc_time": 300,
                    "dec_time": 250,
                    "reverse_settle_s": 0.35,
                },
            )

            # 速度 > 2.0 mm/s 时高亮高速提示并记入运行日志
            self.window._find_child("penSpeedSpin").setValue(2.50)
            self.app.processEvents()
            self.assertTrue(hint.property("highSpeed"))
            self.assertIn("[高速]", hint.text())
            self.window._find_child("penDownDistBtn").click()
            self.app.processEvents()
            motion_cmd = pen_worker._commands.get_nowait()
            self.assertEqual(motion_cmd[2], "pen_down_dist")
            self.assertAlmostEqual(motion_cmd[3][0], 2.50, places=2)
            self.assertIn("高速提示", self.window.log_edit.toPlainText())
        finally:
            ctrl.pen_motor_worker = None

        # 验证 INI 重载保持高级参数且可一键恢复默认
        self.window.close()
        window2 = FusionMainWindow(settings_path=self.ini_path)
        self.assertEqual(
            window2.get_pen_drive_config(),
            {
                "current_ma": 1500,
                "subdivision": 5000,
                "start_speed": 40,
                "acc_time": 300,
                "dec_time": 250,
                "reverse_settle_s": 0.35,
            },
        )
        window2._find_child("penDriveResetBtn").click()
        self.app.processEvents()
        self.assertEqual(
            window2.get_pen_drive_config(),
            {
                "current_ma": 1500,
                "subdivision": 5000,
                "start_speed": 100,
                "acc_time": 100,
                "dec_time": 100,
                "reverse_settle_s": 0.08,
            },
        )
        window2.close()

        # 旧版 v1 默认档位自动迁移至 v2，自定义参数保持不覆盖
        legacy_ini = os.path.join(os.path.dirname(self.ini_path), "legacy_fusion_v1.ini")
        with open(legacy_ini, "w", encoding="utf-8") as fh:
            fh.write(
                "[pen_drive]\n"
                "current_ma=1200\nsubdivision=10000\nstart_speed=30\n"
                "acc_time=200\ndec_time=200\nreverse_settle_ms=250\n"
            )
        w_mig = FusionMainWindow(settings_path=legacy_ini)
        self.assertEqual(
            w_mig.get_pen_drive_config(),
            {
                "current_ma": 1500,
                "subdivision": 5000,
                "start_speed": 100,
                "acc_time": 100,
                "dec_time": 100,
                "reverse_settle_s": 0.08,
            },
        )
        self.assertEqual(int(w_mig._settings.value("pen_drive/profile_version", 0)), 2)
        w_mig.close()

        custom_ini = os.path.join(os.path.dirname(self.ini_path), "custom_fusion_v1.ini")
        with open(custom_ini, "w", encoding="utf-8") as fh:
            fh.write(
                "[pen_drive]\n"
                "current_ma=1600\nsubdivision=4000\nstart_speed=120\n"
                "acc_time=60\ndec_time=80\nreverse_settle_ms=100\n"
            )
        w_custom = FusionMainWindow(settings_path=custom_ini)
        self.assertEqual(
            w_custom.get_pen_drive_config(),
            {
                "current_ma": 1600,
                "subdivision": 4000,
                "start_speed": 120,
                "acc_time": 60,
                "dec_time": 80,
                "reverse_settle_s": 0.10,
            },
        )
        w_custom.close()

    def test_high_res_sdo_velocity_readout_f8_snapshot_and_legacy_fallback(self) -> None:
        v5 = math.pi * 0.15 * 5.0 / (8.0 * 60.0)
        body = bytes((0x7B, 0)) + struct.pack(">10h", 4, 0, 0, 0, 0, 0, 0, 0, 0, 24000)
        legacy_4 = body + bytes((xor_checksum(body), 0x7D))
        e2_5rpm = _dynamic_frame(velocity_raws=(50, 50, -50, -50))

        now_t = [100.0]
        session = ControlSession(clock=lambda: now_t[0])
        session.receive(legacy_4 + e2_5rpm)
        ctrl = self.window.controller
        ctrl._on_chassis_update(session.snapshot())

        vx_lbl = self.window._find_child("vxVal")
        wz_lbl = self.window._find_child("wzVal")
        detail_lbl = self.window._find_child("chassisFrameDetail")
        self.assertEqual(vx_lbl.text(), "+0.0049")
        self.assertEqual(wz_lbl.text(), "+0.0000")
        self.assertIn("SDO 0.1rpm", vx_lbl.toolTip())
        self.assertIn("Vx=+0.004 m/s", detail_lbl.text())
        self.assertIn("SDO 0.1rpm 合成：Vx=+0.0049 m/s (+4.91 mm/s)", detail_lbl.text())

        snap = ctrl.collect_rover_context_snapshot()
        self.assertEqual(snap["chassis"]["velocity_source"], "sdo_velocity")
        self.assertEqual(snap["chassis"]["legacy_vx_m_s"], 0.004)
        self.assertAlmostEqual(snap["chassis"]["vx_m_s"], v5, places=8)

        for width, height in ((1280, 760), (1920, 1080)):
            self.window.resize(width, height)
            self.window.show()
            self.app.processEvents()
            scroll = self.window._find_child("controlScrollArea")
            scroll_widget = self.window._find_child("controlScrollWidget")
            self.assertLessEqual(
                scroll_widget.minimumSizeHint().width(),
                scroll.viewport().width() + 4,
            )

        # Fallback to legacy 24B once SDO data becomes stale
        now_t[0] += 1.0
        session.receive(legacy_4)
        ctrl._on_chassis_update(session.snapshot())
        self.assertEqual(vx_lbl.text(), "+0.004")
        self.assertIn("24B", vx_lbl.toolTip())

        # Live stale-Motor-D recovery: STM32 sends 24B vx=0, but A/B/C SDO still reports +5 rpm
        raw_no_d = bytearray(_dynamic_frame(velocity_raws=(50, 50, -50, 0)))
        struct.pack_into("<H", raw_no_d, 15 + 3 * 58 + 3, 0)
        e2_no_d = _finish(raw_no_d)
        body0 = bytes((0x7B, 0)) + struct.pack(">10h", 0, 0, 0, 0, 0, 0, 0, 0, 0, 24000)
        legacy_0 = body0 + bytes((xor_checksum(body0), 0x7D))
        session.receive(legacy_0 + e2_no_d)
        ctrl._on_chassis_update(session.snapshot())
        self.assertEqual(vx_lbl.text(), "+0.0049")
        self.assertIn("SDO 0.1rpm 余轮降级(缺D轮", vx_lbl.toolTip())
        self.assertIn("SDO 余轮降级(缺D轮)", detail_lbl.text())
        snap_part = ctrl.collect_rover_context_snapshot()
        self.assertEqual(snap_part["chassis"]["velocity_source"], "sdo_velocity_partial")
        self.assertEqual(snap_part["chassis"]["stale_wheels"], ["D"])

    def test_realsense_motion_backend_open_retries_transient_0x8007001f_and_aborts_no_device(self) -> None:
        from d455f_imu import RealSenseMotionBackend

        closed_sensors = []
        start_attempts = [0]

        class _FakeEnum:
            def __init__(self, name: str) -> None:
                self.name = name

            def __eq__(self, other) -> bool:
                return isinstance(other, _FakeEnum) and self.name == other.name

            def __hash__(self) -> int:
                return hash(self.name)

        class _FakeProfile:
            def __init__(self, st_name: str, fps: int) -> None:
                self._st = _FakeEnum(st_name)
                self._fps = fps

            def stream_type(self):
                return self._st

            def format(self):
                return "xyz32f"

            def fps(self):
                return self._fps

        class _FakeSensor:
            def __init__(self, fail_first: bool = True) -> None:
                self._fail_first = fail_first
                self.opened = False

            def get_stream_profiles(self):
                return [_FakeProfile("accel", 100), _FakeProfile("gyro", 200)]

            def open(self, profiles) -> None:
                self.opened = True

            def start(self, queue=None) -> None:
                start_attempts[0] += 1
                if self._fail_first and start_attempts[0] == 1:
                    raise RuntimeError('hr returned: HResult 0x8007001f: "连到系统上的设备没有发挥作用。"')

            def stop(self) -> None:
                pass

            def close(self) -> None:
                closed_sensors.append(self)

        class _FakeDevice:
            def __init__(self, fail_first: bool = True) -> None:
                self._fail_first = fail_first

            def supports(self, key) -> bool:
                return True

            def get_info(self, key) -> str:
                return "Intel RealSense D455F" if key == "name" else "419222300927"

            def query_sensors(self):
                return [_FakeSensor(self._fail_first)]

        devices_holder = [[_FakeDevice(True)]]
        query_count = [0]

        class _FakeCtx:
            def query_devices(self):
                query_count[0] += 1
                return list(devices_holder[0])

        class _FakeRS:
            camera_info = SimpleNamespace(serial_number="sn", name="name")
            stream = SimpleNamespace(accel=_FakeEnum("accel"), gyro=_FakeEnum("gyro"))
            format = SimpleNamespace(motion_xyz32f="xyz32f")

            @staticmethod
            def context():
                return _FakeCtx()

            @staticmethod
            def frame_queue(n: int):
                return []

        backend = RealSenseMotionBackend(max_open_attempts=3, retry_delay_s=0.0, rs_module=_FakeRS)
        desc = backend.open()
        self.assertIn("D455F", desc)
        self.assertIn("419222300927", desc)
        self.assertEqual(start_attempts[0], 2)
        self.assertEqual(len(closed_sensors), 1)
        backend.close()

        # No-device aborts immediately on first attempt without useless retries
        devices_holder[0] = []
        query_count[0] = 0
        backend2 = RealSenseMotionBackend(max_open_attempts=3, retry_delay_s=0.0, rs_module=_FakeRS)
        with self.assertRaisesRegex(RuntimeError, "未检测到"):
            backend2.open()
        self.assertEqual(query_count[0], 1)

    def test_chassis_linear_distance_move_odometry_partial_sdo_and_guards(self) -> None:
        from main import ChassisSerialWorker

        sim_t = [100.0]

        class _ClosedLoopSerial(FakeSerial):
            def __init__(self) -> None:
                super().__init__()
                self.vx_cmd = 0.0
                self.wz_cmd = 0.0

            def write(self, frame: bytes) -> int:
                super().write(frame)
                if len(frame) == 11 and frame[0] == 0x7B and frame[-1] == 0x7D:
                    x_mm_s = struct.unpack(">h", frame[3:5])[0]
                    z_mrad_s = struct.unpack(">h", frame[7:9])[0]
                    self.vx_cmd = x_mm_s / 1000.0
                    self.wz_cmd = z_mrad_s / 1000.0
                return len(frame)

        def _make_partial_d_frame(vx_m_s: float) -> bytes:
            rpm_wheel = vx_m_s * (8.0 * 60.0) / (math.pi * 0.15)
            raw_r = int(round(rpm_wheel * 10.0))
            body = bytes((0x7B, 0)) + struct.pack(">10h", 0, 0, 0, 0, 0, 0, 0, 0, 0, 24000)
            legacy = body + bytes((xor_checksum(body), 0x7D))
            raw = bytearray(_dynamic_frame(velocity_raws=(raw_r, raw_r, -raw_r, 0)))
            struct.pack_into("<H", raw, 15 + 3 * 58 + 3, 0)  # Motor D stale
            return legacy + _finish(raw)

        link = _ClosedLoopSerial()
        ctrl = self.window.controller
        finished_events: list[tuple[bool, str, dict]] = []

        # 1. Seed initial telemetry and run +35 mm linear distance move under partial-D SDO degradation
        worker = ChassisSerialWorker("COM3", ctrl, odom_scale=1.0, clock=lambda: sim_t[0])
        worker.distance_move_finished.connect(lambda ok, msg, summ: finished_events.append((ok, msg, summ)))
        ctrl.chassis_worker = worker
        worker.opened.connect(ctrl._on_chassis_opened)
        worker.update.connect(ctrl._on_chassis_update)

        try:
            fake_open_link = link
            fake_open_link.open()
            worker.session.set_enabled(True)
            worker.session.receive(_make_partial_d_frame(0.0))
            worker._update_odometry(sim_t[0])
            self.window.set_chassis_connected(True)

            self.assertTrue(ctrl.start_chassis_distance_move(35.0, 25.0, source="测试定距"))
            self.assertTrue(worker.is_distance_move_active())
            # Cannot zero odom while moving
            ok_z, _ = worker.zero_odom()
            self.assertFalse(ok_z)

            # Simulate closed-loop 50 ms steps at commanded vx (using partial A/B/C SDO only)
            for _ in range(100):
                sim_t[0] += 0.05
                worker._step_distance_move(sim_t[0])
                worker.session.tick(fake_open_link)
                if not worker.is_distance_move_active():
                    break
                worker.session.receive(_make_partial_d_frame(fake_open_link.vx_cmd))
                worker._update_odometry(sim_t[0])
                self.assertEqual(fake_open_link.wz_cmd, 0.0)

            self.app.processEvents()
            self.assertFalse(worker.is_distance_move_active())
            self.assertEqual(len(finished_events), 1)
            self.assertTrue(finished_events[0][0])
            self.assertAlmostEqual(finished_events[0][2]["traveled_mm"], 35.0, delta=2.0)
            self.assertEqual(finished_events[0][2]["odom_source"], "sdo_velocity_partial")
            self.assertEqual(finished_events[0][2]["stale_wheels"], ["D"])
            snap_after = worker.build_snapshot()
            ctrl._on_chassis_update(snap_after)
            self.assertIn("SDO缺D", self.window._find_child("chassisOdomLabel").text())
            self.assertIn("到位", self.window._find_child("chassisMoveProgressBar").format())

            # 2. Zero odom works once stopped
            ctrl.zero_chassis_odom()
            self.assertAlmostEqual(worker.build_snapshot()["odom"]["x_mm"], 0.0, places=3)

            # 3. Wrong-direction odom triggers automatic emergency stop
            finished_events.clear()
            self.assertTrue(ctrl.start_chassis_distance_move(50.0, 25.0))
            for _ in range(15):
                sim_t[0] += 0.1
                worker._step_distance_move(sim_t[0])
                if not worker.is_distance_move_active():
                    break
                worker.session.receive(_make_partial_d_frame(-0.025))  # moving opposite way!
                worker._update_odometry(sim_t[0])
            self.app.processEvents()
            self.assertFalse(worker.is_distance_move_active())
            self.assertTrue(finished_events and not finished_events[0][0])
            self.assertIn("方向异常", finished_events[0][1])

            # 4. Space E-Stop aborts active distance move cleanly
            sim_t[0] += 0.05
            worker.session.receive(_make_partial_d_frame(0.0))
            worker._update_odometry(sim_t[0])
            self.assertTrue(ctrl.start_chassis_distance_move(60.0, 25.0))
            self.assertTrue(worker.is_distance_move_active())
            self.window.eventFilter(
                self.window,
                QKeyEvent(QEvent.Type.KeyPress, Qt.Key.Key_Space, Qt.KeyboardModifier.NoModifier),
            )
            self.app.processEvents()
            self.assertFalse(worker.is_distance_move_active())
            self.assertFalse(worker.session.snapshot()["moving"])
        finally:
            worker.session.enabled = False
            ctrl.chassis_worker = None

    def test_vision_auto_extrinsics_target_click_board_detect_and_chassis_move(self) -> None:
        from hand_eye_calibration.adapters import SyntheticChessboardCamera
        from main import ChassisSerialWorker

        ctrl = self.window.controller
        vp = self.window.vision_panel
        # calib_mount_a.yaml auto-loaded; its yaml odom_slip_scale (<0.5) must NOT corrupt chassis odom_scale
        self.assertIsNotNone(vp.get_extrinsics_data())
        self.assertEqual(ctrl._chassis_odom_scale, 1.0)
        self.assertIn("外参:已载入", vp.extrinsics_label.text())

        # Render synthetic GP290 11x8 chessboard observed under real calib_mount_a T_C2V
        calib = vp.get_extrinsics_data()
        syn = SyntheticChessboardCamera(
            T_C2V=np.asarray(calib["T_C2V"], dtype=np.float64),
            pose_provider=lambda: (-150.0, 0.0, 0.0),
        )
        rgbd_syn = syn.read_aligned_frame()
        h, w = rgbd_syn.color_bgr.shape[:2]
        intr_syn = rgbd_syn.intrinsics
        rock_mask = np.zeros((1, h, w), dtype=bool)
        rock_mask[0, 320:400, 590:690] = True
        frame = SimpleNamespace(
            sequence=21,
            rgb=rgbd_syn.color_bgr,
            overlay=rgbd_syn.color_bgr.copy(),
            depth=np.zeros((h, w), dtype=np.uint16),
            masks=rock_mask,
            instances=[
                {
                    "display_id": 1,
                    "class_name": "rock",
                    "confidence": 0.91,
                    "length_mm": 45.0,
                    "width_mm": 38.0,
                    "height_mm": 21.0,
                    "surface_area_cm2": 24.0,
                    "depth_coverage_percent": 75.0,
                    "dimension_status": "ok",
                    "axis_status": {},
                    "bbox_xyxy": [590, 320, 690, 400],
                }
            ],
            calibration={
                "profiles": {
                    "rgb": {
                        "width": w,
                        "height": h,
                        "intrinsics": {
                            "fx": float(intr_syn.fx),
                            "fy": float(intr_syn.fy),
                            "ppx": float(intr_syn.cx),
                            "ppy": float(intr_syn.cy),
                            "coefficients": list(intr_syn.coeffs),
                        },
                    }
                }
            },
            reference={"rms_mm": 1.1, "inlier_fraction": 0.90},
            pair_info={"status": "ok", "depth_minus_rgb_ms": 0.8},
            arrival=time.perf_counter(),
            finished=time.perf_counter(),
        )

        # Simulate active vision state + injected frame
        self.window.set_vision_running(True, fresh=True)
        ctrl._on_vision_result_frame(frame)
        self.window.resize(1680, 960)
        self.window.show()
        self.app.processEvents()

        # 1. Detect calibration board -> finds 88 corners & solves ref corner C7 dx_mm
        vp.detect_board_btn.click()
        self.app.processEvents()
        self.assertIsNotNone(ctrl._latest_board_detection)
        self.assertTrue(ctrl._latest_board_detection["detected"])
        self.assertIsNotNone(vp.result_view.board_grid)
        self.assertIsNotNone(ctrl._active_vision_target)
        self.assertIn("ΔX=", vp.target_readout_label.text())
        self.assertTrue(vp.apply_target_btn.isEnabled())

        # 2. Left-click arbitrary pixel on D455F result_view -> resolves target XYZ & dx_mm
        vp.result_view.point_clicked.emit(640.0, 360.0)
        self.app.processEvents()
        self.assertIsNotNone(ctrl._active_vision_target)
        self.assertIn("目标", vp.target_readout_label.text())

        # 3. Click row 0 in rock_table -> resolves rock #1 centroid XYZ & dx_mm
        vp.rock_table.cellClicked.emit(0, 1)
        self.app.processEvents()
        self.assertIn("石块#1", ctrl._active_vision_target["label"])
        solved_dx = float(ctrl._active_vision_target["chassis_displacement_mm"])

        # 4. Fill displacement into chassisDistSpin
        vp.apply_target_btn.click()
        self.app.processEvents()
        self.assertAlmostEqual(self.window.get_chassis_distance_mm(), abs(solved_dx), places=1)

        # 5. Connect chassis with valid telemetry and trigger "定距对位" -> pure-X distance move
        sim_t = [200.0]
        worker = ChassisSerialWorker("COM3", ctrl, odom_scale=1.0, clock=lambda: sim_t[0])
        ctrl.chassis_worker = worker
        body0 = bytes((0x7B, 0)) + struct.pack(">10h", 0, 0, 0, 0, 0, 0, 0, 0, 0, 24000)
        e2_0 = _dynamic_frame(velocity_raws=(0, 0, 0, 0))
        worker.session.set_enabled(True)
        worker.session.receive(body0 + bytes((xor_checksum(body0), 0x7D)) + e2_0)
        worker._update_odometry(sim_t[0])
        self.window.set_chassis_connected(True)
        self.assertTrue(vp.move_target_btn.isEnabled())

        try:
            vp.move_target_btn.click()
            self.app.processEvents()
            self.assertTrue(worker.is_distance_move_active())
            self.assertTrue(worker.session.snapshot()["moving"])
            self.assertEqual(worker.session.snapshot()["target"][1], 0.0)

            snap = ctrl.collect_rover_context_snapshot()
            self.assertTrue(snap["vision_extrinsics"]["loaded"])
            self.assertIsNotNone(snap["vision_extrinsics"]["active_target"])
            self.assertIn("odom_x_mm", snap["chassis"])
        finally:
            worker.cancel_distance_move("测试清理", emit_signal=False)
            worker.session.enabled = False
            ctrl.chassis_worker = None

    def test_layout_memory_restore_and_reset(self) -> None:
        self.window.resize(1480, 880)
        self.window.show()
        self.app.processEvents()

        # 调整主题、模式、曲线显隐、抽屉状态、SDO 折叠及分割条比例
        self.window.toggle_theme()
        self.window.set_control_mode("chassis")
        self.window.set_plot_view_mode("all")
        self.window.set_curve_visible("sensor", False)
        self.window._find_child("bottomStackedWidget").setCurrentIndex(1)
        self.window._find_child("toggleSdoTableBtn").click()
        self.window._find_child("penDriveToggleBtn").click()
        self.window.vision_panel.params_toggle_btn.click()
        main_splitter = self.window._find_child("mainSplitter")
        main_splitter.setSizes([380, 560, 500])
        expected_main_sizes = main_splitter.sizes()
        self.app.processEvents()
        self.window.close()

        # 重建窗口后自动恢复先前布局记忆
        restored = FusionMainWindow(settings_path=self.ini_path)
        restored.show()
        self.app.processEvents()
        try:
            self.assertFalse(restored._dark_theme)
            self.assertEqual(restored._control_mode, "chassis")
            self.assertFalse(restored._find_child("penGroup").isVisible())
            self.assertEqual(restored._plot_view_mode, "all")
            self.assertFalse(restored._curve_visible["sensor"])
            self.assertEqual(restored._find_child("bottomStackedWidget").currentIndex(), 1)
            self.assertTrue(restored._find_child("toggleSdoTableBtn").isChecked())
            self.assertTrue(restored._find_child("penDriveToggleBtn").isChecked())
            self.assertTrue(restored.vision_panel.params_toggle_btn.isChecked())
            self.assertEqual(restored._find_child("mainSplitter").sizes(), expected_main_sizes)

            # 点击“重置布局”恢复默认比例与显隐状态，并立即写入 INI
            restored._find_child("resetLayoutBtn").click()
            self.app.processEvents()
            self.assertEqual(restored._control_mode, "all")
            self.assertTrue(restored._find_child("penGroup").isVisible())
            self.assertEqual(restored._plot_view_mode, "coop")
            self.assertTrue(all(restored._curve_visible.values()))
            self.assertEqual(restored._find_child("bottomStackedWidget").currentIndex(), 0)
            self.assertFalse(restored._find_child("toggleSdoTableBtn").isChecked())
            self.assertFalse(restored._find_child("penDriveToggleBtn").isChecked())
            self.assertFalse(restored.vision_panel.params_toggle_btn.isChecked())
        finally:
            restored.close()
            self.app.processEvents()

    def test_pen_and_cut_sustain_buttons_require_hold_and_stop_on_release_or_blur(self) -> None:
        self.window.show()
        self.window.activateWindow()
        self.app.processEvents()

        ctrl = self.window.controller
        pen_worker = PenMotorWorker("COM6")
        ctrl.pen_motor_worker = pen_worker

        def _drain() -> list[tuple]:
            items = []
            while not pen_worker._commands.empty():
                items.append(pen_worker._commands.get_nowait())
            return items

        try:
            self.window._find_child("penSpeedSpin").setValue(1.75)
            self.window._find_child("cutSpeedSpin").setValue(4.50)

            pen_up = self.window._find_child("penUpSustainBtn")
            pen_dn = self.window._find_child("penDownSustainBtn")
            cut_cw = self.window._find_child("cutCwSustainBtn")
            cut_ccw = self.window._find_child("cutCcwSustainBtn")

            # 单击 clicked 信号不绑定任何连续运动；直接调用 .click() 也会在松开阶段立刻清队列停机，绝不锁存连续运动
            for btn in (pen_up, pen_dn, cut_cw, cut_ccw):
                btn.clicked.emit()
            self.app.processEvents()
            self.assertEqual(_drain(), [])

            pen_up.click()
            pen_dn.click()
            cut_cw.click()
            cut_ccw.click()
            self.app.processEvents()
            click_cmds = _drain()
            self.assertTrue(all(c[2] in ("pen_stop", "cut_stop") and c[0] == -100 for c in click_cmds))
            self.assertFalse(any(bool(b.property("active")) for b in (pen_up, pen_dn, cut_cw, cut_ccw)))

            # 贯入长按上升 -> 队列按设定速度启动；松开 -> 紧急停机
            QTest.mousePress(pen_up, Qt.MouseButton.LeftButton, Qt.KeyboardModifier.NoModifier)
            self.app.processEvents()
            cmds = _drain()
            self.assertEqual(len(cmds), 1)
            self.assertEqual(cmds[0][2], "pen_up_sustain")
            self.assertAlmostEqual(cmds[0][3][0], 1.75, places=2)
            self.assertTrue(bool(pen_up.property("active")))

            QTest.mouseRelease(pen_up, Qt.MouseButton.LeftButton, Qt.KeyboardModifier.NoModifier)
            self.app.processEvents()
            cmds = _drain()
            self.assertEqual(len(cmds), 1)
            self.assertEqual(cmds[0][0], -100)
            self.assertEqual(cmds[0][2], "pen_stop")
            self.assertFalse(bool(pen_up.property("active")))

            # 贯入长按下降 + 窗口失焦 -> 自动急停并清除高亮
            QTest.mousePress(pen_dn, Qt.MouseButton.LeftButton, Qt.KeyboardModifier.NoModifier)
            self.app.processEvents()
            cmds = _drain()
            self.assertEqual(len(cmds), 1)
            self.assertEqual(cmds[0][2], "pen_down_sustain")
            self.assertAlmostEqual(cmds[0][3][0], 1.75, places=2)
            self.assertTrue(bool(pen_dn.property("active")))

            self.window.eventFilter(self.window, QEvent(QEvent.Type.WindowDeactivate))
            self.app.processEvents()
            cmds = _drain()
            self.assertEqual(len(cmds), 1)
            self.assertEqual(cmds[0][0], -100)
            self.assertEqual(cmds[0][2], "pen_stop")
            self.assertFalse(bool(pen_dn.property("active")))
            QTest.mouseRelease(pen_dn, Qt.MouseButton.LeftButton, Qt.KeyboardModifier.NoModifier)
            self.app.processEvents()
            self.assertEqual(_drain(), [])

            # 剪切长按顺转 -> 按设定速度启动；松开 -> 紧急停机
            QTest.mousePress(cut_cw, Qt.MouseButton.LeftButton, Qt.KeyboardModifier.NoModifier)
            self.app.processEvents()
            cmds = _drain()
            self.assertEqual(len(cmds), 1)
            self.assertEqual(cmds[0][2], "cut_cw_sustain")
            self.assertAlmostEqual(cmds[0][3][0], 4.50, places=2)
            self.assertTrue(bool(cut_cw.property("active")))

            QTest.mouseRelease(cut_cw, Qt.MouseButton.LeftButton, Qt.KeyboardModifier.NoModifier)
            self.app.processEvents()
            cmds = _drain()
            self.assertEqual(len(cmds), 1)
            self.assertEqual(cmds[0][0], -100)
            self.assertEqual(cmds[0][2], "cut_stop")
            self.assertFalse(bool(cut_cw.property("active")))

            # 剪切长按逆转 + 窗口失焦 -> 自动急停并清除高亮
            QTest.mousePress(cut_ccw, Qt.MouseButton.LeftButton, Qt.KeyboardModifier.NoModifier)
            self.app.processEvents()
            cmds = _drain()
            self.assertEqual(len(cmds), 1)
            self.assertEqual(cmds[0][2], "cut_ccw_sustain")
            self.assertAlmostEqual(cmds[0][3][0], 4.50, places=2)
            self.assertTrue(bool(cut_ccw.property("active")))

            self.window.eventFilter(self.window, QEvent(QEvent.Type.WindowDeactivate))
            self.app.processEvents()
            cmds = _drain()
            self.assertEqual(len(cmds), 1)
            self.assertEqual(cmds[0][0], -100)
            self.assertEqual(cmds[0][2], "cut_stop")
            self.assertFalse(bool(cut_ccw.property("active")))
            QTest.mouseRelease(cut_ccw, Qt.MouseButton.LeftButton, Qt.KeyboardModifier.NoModifier)
            self.app.processEvents()
            self.assertEqual(_drain(), [])
        finally:
            ctrl.pen_motor_worker = None

    def test_chassis_drive_mode_switch_click_vs_hold_deadman_and_persistence(self) -> None:
        link = FakeSerial()
        link.receive_bytes.extend(_compact_frame())
        ctrl = self.window.controller
        with patch("main.serial.Serial", return_value=link):
            ctrl.connect_chassis("COM3")
            self._pump_until(
                lambda: self.window.chassis_buttons[0].isEnabled()
                and ctrl.chassis_worker.session.snapshot()["sdo_frames"] >= 1
            )
            self.window.show()
            self.window.activateWindow()
            self.app.processEvents()
            self.window._find_child("chassisSpeedSpin").setValue(35.0)

            click_mode_btn = self.window._find_child("chassisDriveClickBtn")
            hold_mode_btn = self.window._find_child("chassisDriveHoldBtn")
            fwd_btn = self.window._find_child("chassisFwdBtn")
            bwd_btn = self.window._find_child("chassisBwdBtn")

            # 1. 默认点击持续模式
            self.assertEqual(self.window.chassis_drive_mode(), CHASSIS_DRIVE_MODE_CLICK)
            self.assertTrue(click_mode_btn.isChecked())
            fwd_btn.click()
            self.app.processEvents()
            self.assertTrue(ctrl.chassis_worker.is_continuous_drive_active())
            snap_click = ctrl.chassis_worker.build_snapshot()
            self.assertEqual(snap_click["continuous_drive"]["mode"], "click")
            self.assertAlmostEqual(snap_click["target"][0], 0.035, places=3)
            self.assertEqual(snap_click["target"][1], 0.0)

            # 2. 切换至“长按运行”自动停机；此模式下单击不启动
            hold_mode_btn.click()
            self.app.processEvents()
            self.assertEqual(self.window.chassis_drive_mode(), CHASSIS_DRIVE_MODE_HOLD)
            self.assertFalse(ctrl.chassis_worker.is_continuous_drive_active())
            self.assertFalse(ctrl.chassis_worker.session.snapshot()["moving"])

            fwd_btn.click()
            self.app.processEvents()
            self.assertFalse(ctrl.chassis_worker.is_continuous_drive_active())
            self.assertFalse(ctrl.chassis_worker.session.snapshot()["moving"])

            # 3. 长按前进 -> 松开即停
            QTest.mousePress(fwd_btn, Qt.MouseButton.LeftButton, Qt.KeyboardModifier.NoModifier)
            self.app.processEvents()
            snap_hold = ctrl.chassis_worker.build_snapshot()
            self.assertTrue(ctrl.chassis_worker.is_continuous_drive_active())
            self.assertEqual(snap_hold["continuous_drive"]["mode"], "hold")
            self.assertAlmostEqual(snap_hold["target"][0], 0.035, places=3)
            self.assertEqual(snap_hold["target"][1], 0.0)

            QTest.mouseRelease(fwd_btn, Qt.MouseButton.LeftButton, Qt.KeyboardModifier.NoModifier)
            self.app.processEvents()
            self.assertFalse(ctrl.chassis_worker.is_continuous_drive_active())
            self.assertFalse(ctrl.chassis_worker.session.snapshot()["moving"])

            # 4. 长按后退 + 窗口失焦即停
            QTest.mousePress(bwd_btn, Qt.MouseButton.LeftButton, Qt.KeyboardModifier.NoModifier)
            self.app.processEvents()
            self.assertTrue(ctrl.chassis_worker.is_continuous_drive_active())
            self.assertAlmostEqual(ctrl.chassis_worker.session.snapshot()["target"][0], -0.035, places=3)
            self.assertEqual(ctrl.chassis_worker.session.snapshot()["target"][1], 0.0)

            self.window.eventFilter(self.window, QEvent(QEvent.Type.WindowDeactivate))
            self.app.processEvents()
            self.assertFalse(ctrl.chassis_worker.is_continuous_drive_active())
            self.assertFalse(ctrl.chassis_worker.session.snapshot()["moving"])
            QTest.mouseRelease(bwd_btn, Qt.MouseButton.LeftButton, Qt.KeyboardModifier.NoModifier)
            self.app.processEvents()

            # 5. 工人级死人开关租约超时保护（无 UI 心跳时自动刹停）
            self.assertTrue(ctrl.start_chassis_continuous_drive(1, 35.0, hold_mode=True))
            self.assertTrue(ctrl.chassis_worker.is_continuous_drive_active())
            now_clk = ctrl.chassis_worker.session.clock()
            ctrl.chassis_worker._step_continuous_drive(now_clk + 0.5)
            self.assertFalse(ctrl.chassis_worker.is_continuous_drive_active())
            self.assertFalse(ctrl.chassis_worker.session.snapshot()["moving"])

            ctrl.disconnect_chassis()
            self._pump_until(lambda: ctrl.chassis_worker is None)

        # 6. INI 持久化恢复长按模式
        self.window.close()
        with patch("main.serial.list_ports", create=True):
            reopened = FusionMainWindow(settings_path=self.ini_path)
        try:
            self.assertEqual(reopened.chassis_drive_mode(), CHASSIS_DRIVE_MODE_HOLD)
            self.assertTrue(reopened._find_child("chassisDriveHoldBtn").isChecked())
            self.assertFalse(reopened._find_child("chassisDriveClickBtn").isChecked())
        finally:
            reopened.close()
            self.app.processEvents()


if __name__ == "__main__":
    unittest.main()

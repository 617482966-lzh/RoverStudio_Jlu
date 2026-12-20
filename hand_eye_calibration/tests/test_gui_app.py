# -*- coding: utf-8 -*-
"""Offscreen PySide6 unit & end-to-end integration tests for `hand_eye_calibration/gui_app.py`."""

from __future__ import annotations

import os
from pathlib import Path
import sys
import tempfile
import time
import unittest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PySide6.QtCore import QPoint, Qt
from PySide6.QtTest import QTest
from PySide6.QtWidgets import QApplication, QPushButton

PROJECT_ROOT = Path(__file__).resolve().parents[2]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from hand_eye_calibration.gui_app import HandEyeCalibrationWindow, ensure_offscreen_chinese_fonts


class TestHandEyeGuiApp(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.app = QApplication.instance() or QApplication([])
        ensure_offscreen_chinese_fonts(cls.app)

    def setUp(self) -> None:
        self.windows: list[HandEyeCalibrationWindow] = []

    def tearDown(self) -> None:
        for w in self.windows:
            try:
                w.close()
            except Exception:
                pass
        for _ in range(5):
            self.app.processEvents()

    def _pump_until(self, predicate, *, timeout_s: float = 20.0) -> None:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            self.app.processEvents()
            if predicate():
                return
            time.sleep(0.02)
        self.app.processEvents()
        self.assertTrue(predicate(), f"Condition not satisfied within {timeout_s:.1f}s")

    def _wait_idle(self, win: HandEyeCalibrationWindow, *, timeout_s: float = 20.0) -> None:
        self._pump_until(
            lambda: (not win._task_active) and (win._worker is None or not win._worker.isRunning()),
            timeout_s=timeout_s,
        )

    def _new_window(self, **kwargs) -> HandEyeCalibrationWindow:
        win = HandEyeCalibrationWindow(**kwargs)
        win.interactive_dialogs = False
        self.windows.append(win)
        return win

    def test_gui_dark_light_layout_and_zero_clipping(self) -> None:
        win = self._new_window(mock_default=True, theme="dark")
        tab_buttons = {
            0: (
                win.sGroundSpin,
                win.boardThickSpin,
                win.squareSizeSpin,
                win.refRowSpin,
                win.refColSpin,
                win.refOffsetYSpin,
                win.distEntryModeCombo,
                win.manualDistInputEdit,
                win.manualLatInputEdit,
                win.homeTopBtn,
                win.boardHoverSpeedSpin,
                win.quickFwdBtn,
                win.quickStopBtn,
                win.quickBwdBtn,
                win.captureStationBtn,
                win.saveRawStationsBtn,
                win.loadRawStationsBtn,
                win.solveManualBtn,
                win.startCalibBtn,
                win.imuCalibBtn,
                win.imuHoldCheck,
                win.imuSignCombo,
            ),
            1: (
                win.detectBoardBtn,
                win.showCornerIdxCheck,
                win.targetSnapCornerCheck,
                win.targetRowSpin,
                win.targetColSpin,
                win.pickCornerTargetBtn,
                win.clearTargetBtn,
                win.targetXyzSourceCombo,
                win.calcTargetXyzBtn,
                win.targetMoveDxSpin,
                win.targetMoveSpeedSpin,
                win.targetMoveModeCombo,
                win.chassisDirModeCombo,
                win.chassisDistScaleSpin,
                win.moveToTargetXBtn,
                win.targetMoveStopBtn,
                win.targetMoveProgressBar,
                win.startPenBtn,
            ),
            2: (
                win.manFwdSpeedSpin,
                win.manBwdSpeedSpin,
                win.manDistSpin,
                win.manMoveFwdDistBtn,
                win.manMoveBwdDistBtn,
                win.manDistStopBtn,
                win.manReturnZeroBtn,
                win.manDistProgressBar,
                win.manFwdBtn,
                win.interlockCheck,
                win.limitModeCombo,
                win.limitRegEdit,
                win.refreshAuditBtn,
                win.imuSignHintLbl,
            ),
        }
        for w_px, h_px in ((1520, 920), (1280, 760)):
            win.resize(w_px, h_px)
            win.show()
            for theme in ("dark", "light"):
                win._apply_theme(theme)
                for tab_idx in range(win.leftTabs.count()):
                    win.leftTabs.setCurrentIndex(tab_idx)
                    self.app.processEvents()
                    sa = win.leftTabs.widget(tab_idx)
                    self.assertEqual(sa.horizontalScrollBar().maximum(), 0)
                    self.assertGreater(win.leftTabs.width(), 400)
                    self.assertGreater(win.videoCanvas.width(), 300)
                    self.assertGreater(win.videoCanvas.height(), 150)
                    for tbtn in tab_buttons.get(tab_idx, ()):
                        self.assertTrue(tbtn.isVisible())
                        self.assertGreater(tbtn.width(), 35)
                        self.assertGreater(tbtn.height(), 18)

            for btn in (
                win.mockCheck,
                win.chassisPortCombo,
                win.penPortCombo,
                win.refreshPortsBtn,
                win.connectBtn,
                win.connectCamBtn,
                win.estopBtn,
                win.themeBtn,
            ):
                self.assertTrue(btn.isVisible())
                self.assertGreater(btn.width(), 40)
                self.assertGreater(btn.height(), 18)
                right_in_win = btn.mapTo(win, QPoint(btn.width() - 1, 0)).x()
                self.assertLessEqual(right_in_win, win.width())

    def test_gui_mock_end_to_end_interlock_calibration_and_verify_plunge(self) -> None:
        win = self._new_window(mock_default=True, theme="dark")
        win.resize(1440, 880)
        win.show()
        self.app.processEvents()

        # 1. Verify default state: interlock disabled, 2.0 mm/s board hover/retract
        self.assertFalse(win.interlockCheck.isChecked())
        self.assertEqual(win.boardHoverSpeedSpin.value(), 2.0)

        # Connect mock serial hardware & camera independently, confirm live RGB-D preview renders
        win.connectBtn.click()
        win.connectCamBtn.click()
        self.app.processEvents()
        self.assertTrue(win._hw_connected)
        self.assertTrue(win._cam_connected)
        self.assertTrue(win._connected)
        self.assertFalse(win.guard.interlock_enabled)
        self.assertIn("已关闭", win.tileInterlockVal.text())
        self.assertTrue(win.videoCanvas.has_pixmap())
        self.assertIn("11×8", win.visionInfoLabel.text())

        # 2a. With default interlock OFF: jogging Z down does NOT freeze vision & chassis moves freely
        win.jogStepSpin.setValue(1.5)
        win.jogDownBtn.click()
        self._wait_idle(win)
        self.assertAlmostEqual(win.pen_backend.z_mm, 1.5, delta=0.25)
        self.assertFalse(win.guard.vision_frozen)

        win.manFwdBtn.click()
        self.app.processEvents()
        self.assertNotIn("INTERLOCK", win.logEdit.toPlainText())
        self.assertGreater(win.chassis_backend.cmd_vx, 0.0)
        win.manStopBtn.click()
        self.app.processEvents()
        win.chassis_backend.true_x_mm = 0.0
        win.chassis_backend.zero_odom()

        # 2b. Enabling interlock enforces vision freeze + blocks chassis when Z is not at top
        win.interlockCheck.setChecked(True)
        self.app.processEvents()
        self.assertTrue(win.guard.interlock_enabled)
        win.jogDownBtn.click()
        self._wait_idle(win)
        self.assertAlmostEqual(win.pen_backend.z_mm, 3.0, delta=0.25)
        self.assertTrue(win.guard.vision_frozen)

        win.manFwdBtn.click()
        self.app.processEvents()
        self.assertIn("INTERLOCK", win.logEdit.toPlainText())
        self.assertAlmostEqual(win.chassis_backend.true_x_mm, 0.0, delta=0.1)
        self.assertGreater(win.auditTable.rowCount(), 0)

        # 3. Home Z back to top -> verify unlock & vision unfreeze, then disable interlock (default)
        win.homeTopBtn.click()
        self._wait_idle(win)
        self.assertAlmostEqual(win.pen_backend.z_mm, 0.0, delta=0.2)
        self.assertFalse(win.guard.vision_frozen)
        win.interlockCheck.setChecked(False)
        self.app.processEvents()
        self.assertFalse(win.guard.interlock_enabled)

        # 4. Function 2b board alignment hover (12.0 - 1.5 = 10.5 mm) & slow retract at default 2.0 mm/s
        win.sGroundSpin.setValue(12.0)
        win.boardHoverBtn.click()
        self._wait_idle(win, timeout_s=25.0)
        self.assertAlmostEqual(win.pen_backend.z_mm, 10.5, delta=0.35)
        self.assertFalse(win.guard.vision_frozen)
        self.assertEqual(win.pen_backend.motion_log[-1]["speed_mm_s"], 2.0)

        win.boardRetractBtn.click()
        self._wait_idle(win, timeout_s=25.0)
        self.assertAlmostEqual(win.pen_backend.z_mm, 0.0, delta=0.2)
        self.assertEqual(win.pen_backend.motion_log[-1]["cmd"], "return_to_top")
        self.assertEqual(win.pen_backend.motion_log[-1]["speed_mm_s"], 2.0)

        # 5. Function 3 auto 3-stop reverse calibration + YAML export + diagnostics table
        win.sGroundSpin.setValue(120.0)
        with tempfile.TemporaryDirectory() as tmp:
            calib_yaml = Path(tmp) / "gui_calib_mount_a.yaml"
            win.settleSpin.setValue(0.05)
            win.askRulerCheck.setChecked(False)
            win.calibOutEdit.setText(str(calib_yaml))
            win.startCalibBtn.click()

            self._wait_idle(win, timeout_s=60.0)
            self.assertTrue(calib_yaml.is_file())
            self.assertEqual(win.stationTable.rowCount(), 3)
            self.assertIn("T_C2V", win.tMatrixText.toPlainText())
            self.assertEqual(win.calibLoadEdit.text(), str(calib_yaml))
            self.assertIsNotNone(win._calib_data)

            # 6. Switch to Tab 2 (Verify mode -2.0 mm): reset mock rover start offset to -260 mm
            #    (exercising fast 70 -> creep 20 -> blind/arrive -> 2-stage plunge) & wait for hover
            win.chassis_backend.true_x_mm = -260.0
            win.chassis_backend.true_y_mm = 12.0
            win.chassis_backend.true_yaw_rad = 0.01
            win.chassis_backend.zero_odom()
            win.leftTabs.setCurrentIndex(1)
            win.penModeCombo.setCurrentIndex(0)
            self.app.processEvents()
            win.startPenBtn.click()

            self._pump_until(lambda: win.confirmHoverRetractBtn.isEnabled(), timeout_s=45.0)
            self.assertAlmostEqual(win.pen_backend.z_mm, 118.0, delta=0.35)
            self.assertFalse(win.guard.vision_frozen)

            win.confirmHoverRetractBtn.click()
            self._wait_idle(win, timeout_s=20.0)
            self.assertFalse(win.confirmHoverRetractBtn.isEnabled())
            self.assertAlmostEqual(win.pen_backend.z_mm, 0.0, delta=0.2)
            self.assertFalse(win.guard.vision_frozen)
            self.assertIn("COMPLETE", win.logEdit.toPlainText())

    def test_gui_imu_heading_hold_controls_and_drift_suppression(self) -> None:
        import math

        win = self._new_window(mock_default=True, theme="dark")
        win.show()
        self.app.processEvents()

        win.connectBtn.click()
        win.connectCamBtn.click()
        self.app.processEvents()
        self.assertIsNotNone(win.imu_backend)
        self.assertFalse(win.imuHoldCheck.isChecked())
        self.assertFalse(win.chassis_ad.imu_cfg.enabled)
        self.assertIn("仅监测", win.tileImuVal.text())

        win.imuCalibBtn.click()
        self._wait_idle(win, timeout_s=10.0)
        self.assertIn("[IMU]", win.logEdit.toPlainText())

        win.imuSignCombo.setCurrentIndex(1)
        self.app.processEvents()
        self.assertEqual(win.chassis_ad.imu_cfg.yaw_sign, -1.0)
        win.imuSignCombo.setCurrentIndex(0)

        win.imuHoldCheck.setChecked(True)
        self.app.processEvents()
        self.assertTrue(win.chassis_ad.imu_cfg.enabled)
        self.assertIn("防偏开", win.tileImuVal.text())

        # Fixed-distance UI buttons must remain strictly open-loop straight (wz == 0) even if imuHoldCheck is toggled
        win.chassis_backend.command_history.clear()
        win.manDistSpin.setValue(25.0)
        win.manVxSpin.setValue(35.0)
        win.manMoveFwdDistBtn.click()
        self._wait_idle(win, timeout_s=15.0)
        self.assertTrue(all(abs(wz) < 1e-9 for _, wz in win.chassis_backend.command_history))

        win.chassis_backend.yaw_drift_bias_rad_s = 0.03
        res = win.guarded_chassis.move_linear_distance_mm(-140.0, speed_mm_s=35.0)
        self.assertTrue(res["imu_heading_used"])
        self.assertLess(abs(math.degrees(win.chassis_backend.true_yaw_rad)), 0.8)

        win.imuHoldCheck.setChecked(False)
        self.app.processEvents()
        self.assertFalse(win.chassis_ad.imu_cfg.enabled)
        self.assertIn("仅监测", win.tileImuVal.text())

    def test_gui_connect_failure_cleans_up_opened_ports(self) -> None:
        from unittest.mock import patch
        from hand_eye_calibration.hardware_interfaces import OdomPose

        created: dict[str, object] = {}

        class _FakeChassisBe:
            def __init__(self, _port: str) -> None:
                self.closed = False
                created["chassis"] = self

            def open(self) -> None:
                return None

            def wait_for_telemetry(self, timeout_s: float = 1.5) -> bool:
                return True

            def get_odom_pose(self, stale_timeout_s: float = 0.5) -> OdomPose:
                return OdomPose(
                    x_mm=0.0,
                    y_mm=0.0,
                    yaw_rad=0.0,
                    reverse_odom_mm=0.0,
                    vx_m_s=0.0,
                    wz_rad_s=0.0,
                    timestamp_s=time.monotonic(),
                    valid=True,
                )

            def stop(self) -> None:
                return None

            def close(self) -> None:
                self.closed = True

        class _FakePenBe:
            def __init__(self, _port: str, **_kwargs) -> None:
                self.closed = False
                created["pen"] = self

            def open(self) -> str:
                return "Fake RS485 COM5"

            def get_position_mm(self) -> float:
                return 0.0

            def read_upper_limit_switch(self) -> bool:
                return True

            def emergency_stop(self) -> None:
                return None

            def close(self) -> None:
                self.closed = True

        class _FailingPenBe(_FakePenBe):
            def open(self) -> str:
                raise RuntimeError("COM5 RS485 open timeout")

        def _failing_cam(**_kwargs):
            raise RuntimeError('hr returned: HResult 0x8007001f: "连到系统上的设备没有发挥作用。"')

        # Case 1: Z-axis fails after chassis opens -> chassis port is cleaned up cleanly
        win1 = self._new_window(mock_default=False, theme="dark")
        win1.chassisPortCombo.setEditText("COM9")
        win1.penPortCombo.setEditText("COM5")
        win1.show()
        self.app.processEvents()
        with (
            patch("hand_eye_calibration.gui_app.ChassisBridge", _FakeChassisBe),
            patch("hand_eye_calibration.gui_app.RS485ZAxisAdapter", _FailingPenBe),
        ):
            win1.connectBtn.click()
            self.app.processEvents()
        self.assertFalse(win1._hw_connected)
        self.assertIsNone(win1.chassis_backend)
        self.assertIsNone(win1.pen_backend)
        self.assertTrue(created["chassis"].closed)
        self.assertIn("连接底盘/Z轴失败", win1.logEdit.toPlainText())

        # Case 2: Hardware opens cleanly, then camera fails 0x8007001f -> camera failure does NOT drop hardware!
        created.clear()
        win = self._new_window(mock_default=False, theme="dark")
        win.chassisPortCombo.setEditText("COM9")
        win.penPortCombo.setEditText("COM5")
        win.show()
        self.app.processEvents()

        with (
            patch("hand_eye_calibration.gui_app.ChassisBridge", _FakeChassisBe),
            patch("hand_eye_calibration.gui_app.RS485ZAxisAdapter", _FakePenBe),
            patch("hand_eye_calibration.gui_app.resolve_interactive_limit_mode", return_value="encoder_zero_only") as mock_lim,
            patch("hand_eye_calibration.gui_app.RealSenseRGBDCamera", _failing_cam),
        ):
            win.connectBtn.click()
            self.app.processEvents()
            mock_lim.assert_not_called()
            self.assertTrue(win._hw_connected)
            self.assertFalse(win._cam_connected)
            self.assertIsNotNone(win.chassis_backend)
            self.assertIsNotNone(win.pen_backend)

            win.connectCamBtn.click()
            self.app.processEvents()

        self.assertFalse(win._cam_connected)
        self.assertTrue(win._hw_connected)
        self.assertIsNone(win.cam_backend)
        self.assertFalse(created["chassis"].closed)
        self.assertFalse(created["pen"].closed)
        self.assertIn("连接相机失败", win.logEdit.toPlainText())

        win.connectBtn.click()
        self.app.processEvents()
        self.assertFalse(win._connected)
        self.assertTrue(created["chassis"].closed)
        self.assertTrue(created["pen"].closed)

    def test_gui_estop_stops_hardware_and_aborts_waiting_prompt(self) -> None:
        win = self._new_window(mock_default=True, theme="dark")
        win.show()
        self.app.processEvents()
        win.connectBtn.click()
        win.connectCamBtn.click()
        self.app.processEvents()

        # Quick mock calibration yaml preload
        from hand_eye_calibration.adapters import make_gp290_default_extrinsics

        calib = {
            "T_C2V": make_gp290_default_extrinsics().tolist(),
            "s_ground_mm": 120.0,
            "odom_slip_scale": 0.96,
            "board_thickness_mm": 0.0,
            "mount_euler_deg": {"pitch_deg": 40.0, "yaw_deg": 0.0, "roll_deg": 0.0},
            "so3_check": {"det": 1.0},
        }
        win._apply_loaded_calib(calib)
        win.leftTabs.setCurrentIndex(1)
        win.startPenBtn.click()

        self._pump_until(lambda: win.confirmHoverRetractBtn.isEnabled(), timeout_s=45.0)
        win.estopBtn.click()
        self._wait_idle(win, timeout_s=10.0)

        self.assertTrue(win.pen_backend.emergency_stopped)
        self.assertFalse(win.confirmHoverRetractBtn.isEnabled())
        self.assertIn("E-STOP", win.logEdit.toPlainText())

    def test_gui_manual_capture_and_offline_post_measurement_resolve(self) -> None:
        from hand_eye_calibration.calibration_workflow import load_calib_yaml

        win = self._new_window(mock_default=True, theme="dark")
        win.resize(1480, 900)
        win.show()
        self.app.processEvents()

        # Before connect: offline JSON load works, hardware capture disabled
        self.assertTrue(win.loadRawStationsBtn.isEnabled())
        self.assertFalse(win.captureStationBtn.isEnabled())

        win.connectBtn.click()
        win.connectCamBtn.click()
        self.app.processEvents()
        self.assertTrue(win._connected)
        self.assertTrue(win.captureStationBtn.isEnabled())

        # Capture 3 stops in non-monotonic forward/backward order [260 -> 510 -> 370]
        # while giving intentionally inaccurate wheel odometry
        for true_x, fake_odom_x in ((-260.0, -315.0), (-510.0, -610.0), (-370.0, -430.0)):
            win.chassis_backend.true_x_mm = true_x
            win.chassis_backend.odom_x_mm = fake_odom_x
            win.captureStationBtn.click()
            self._wait_idle(win, timeout_s=30.0)

        self.assertEqual(win.manualStationsTable.rowCount(), 3)
        self.assertTrue(win.solveManualBtn.isEnabled())

        # Invalid edits ("abc", "-40") must be rejected cleanly
        win.manualStationsTable.item(0, 3).setText("abc")
        self.app.processEvents()
        self.assertEqual(win.manualStationsTable.item(0, 3).text(), "")
        win.manualStationsTable.item(0, 3).setText("-40")
        self.app.processEvents()
        self.assertEqual(win.manualStationsTable.item(0, 3).text(), "")

        with tempfile.TemporaryDirectory() as tmp:
            raw_json = Path(tmp) / "manual_stations.json"
            out_yaml = Path(tmp) / "manual_calib.yaml"
            win.save_raw_stations_file(raw_json)
            self.assertTrue(raw_json.is_file())

            # Disconnect hardware & camera, clear table, then load & solve completely offline!
            win.connectBtn.click()
            win.connectCamBtn.click()
            self.app.processEvents()
            self.assertFalse(win._connected)
            self.assertFalse(win.captureStationBtn.isEnabled())
            self.assertTrue(win.loadRawStationsBtn.isEnabled())

            win.clearStationsBtn.click()
            self.assertEqual(win.manualStationsTable.rowCount(), 0)
            self.assertFalse(win.solveManualBtn.isEnabled())

            win.load_raw_stations_file(raw_json)
            self.assertEqual(win.manualStationsTable.rowCount(), 3)
            self.assertTrue(win.solveManualBtn.isEnabled())

            for row_idx, meas_mm in enumerate(("260.0", "510.0", "370.0")):
                win.manualStationsTable.item(row_idx, 3).setText(meas_mm)
            self.app.processEvents()

            win.calibOutEdit.setText(str(out_yaml))
            win.solveManualBtn.click()
            self.app.processEvents()

            self.assertTrue(out_yaml.is_file())
            loaded_yaml = load_calib_yaml(out_yaml)
            self.assertEqual(loaded_yaml["distance_source_mode"], "measured_per_station")
            self.assertAlmostEqual(loaded_yaml["optical_scale_vs_measured"], 1.0, delta=0.03)
            self.assertLess(loaded_yaml["residual_rms_3d_mm"], 5.0)
            self.assertEqual(win.stationTable.rowCount(), 3)
            self.assertIn("T_C2V", win.tMatrixText.toPlainText())
            self.assertIn("手动实测", win.calibMetricsLabel.text())

        # Delete selected row (row 1) -> rowCount drops from 3 to 2
        win.manualStationsTable.selectRow(1)
        win.deleteStationBtn.click()
        self.assertEqual(win.manualStationsTable.rowCount(), 2)

    def test_gui_camera_only_full_manual_step_distance_and_lateral_calibration(self) -> None:
        from hand_eye_calibration.calibration_workflow import load_calib_yaml

        win = self._new_window(mock_default=True, theme="dark")
        win.resize(1480, 900)
        win.show()
        self.app.processEvents()

        # Enter all manual geometry parameters before connecting camera-only
        win.sGroundSpin.setValue(128.5)
        win.boardThickSpin.setValue(2.5)
        win.squareSizeSpin.setValue(20.0)
        win.refRowSpin.setValue(1)
        win.refColSpin.setValue(5)
        win.refOffsetYSpin.setValue(10.0)
        win.set_mock_camera_pose(-260.0, -10.0, 0.0)

        # Click ONLY "连接相机" without connecting chassis/Z-axis
        win.connectCamBtn.click()
        self.app.processEvents()
        self.assertTrue(win._connected)
        self.assertTrue(win._cam_connected)
        self.assertFalse(win._hw_connected)
        self.assertIsNone(win.chassis_backend)
        self.assertIsNone(win.pen_backend)
        self.assertIsNone(win.guard)
        self.assertIsNotNone(win.cam_backend)
        self.assertTrue(win.captureStationBtn.isEnabled())
        self.assertFalse(win.quickFwdBtn.isEnabled())
        self.assertFalse(win.homeTopBtn.isEnabled())
        self.assertFalse(win.boardHoverBtn.isEnabled())
        self.assertFalse(win.startCalibBtn.isEnabled())
        self.assertFalse(win.startPenBtn.isEnabled())
        self.assertIn("未连接", win.tileChassisVal.text())
        self.assertIn("未连接", win.tilePenVal.text())

        # Capture 3 stops using relative step input ("步长 Δd") and lateral shift Δy
        win.distEntryModeCombo.setCurrentIndex(0)
        stops = [
            (260.0, 0.0, "260", "0"),
            (510.0, -20.0, "250", "-20"),
            (370.0, 15.0, "-140", "15"),
        ]
        for cum_d, lat_d, step_txt, lat_txt in stops:
            win.set_mock_camera_pose(-cum_d, -(10.0 + lat_d), 0.0)
            win.manualDistInputEdit.setText(step_txt)
            win.manualLatInputEdit.setText(lat_txt)
            win.captureStationBtn.click()
            self._wait_idle(win, timeout_s=30.0)

        self.assertEqual(win.manualStationsTable.rowCount(), 3)
        self.assertEqual(win.manualDistInputEdit.text(), "")
        self.assertEqual(win.manualLatInputEdit.text(), "")
        self.assertEqual(
            [win.manualStationsTable.item(r, 2).text() for r in range(3)],
            ["+260.0", "+250.0", "-140.0"],
        )
        self.assertEqual(
            [win.manualStationsTable.item(r, 3).text() for r in range(3)],
            ["260.00", "510.00", "370.00"],
        )
        self.assertEqual(
            [win.manualStationsTable.item(r, 4).text() for r in range(3)],
            ["0.0", "-20.0", "15.0"],
        )

        # Editing Col 2 (step Δd) cascades downstream cumulative distances cleanly
        win.manualStationsTable.item(0, 2).setText("265")
        self.app.processEvents()
        self.assertEqual(
            [win.manualStationsTable.item(r, 3).text() for r in range(3)],
            ["265.00", "515.00", "375.00"],
        )
        win.manualStationsTable.item(0, 2).setText("260")
        self.app.processEvents()

        # Editing Col 3 (cumulative) updates only its own row + adjacent step deltas
        win.manualStationsTable.item(1, 3).setText("500")
        self.app.processEvents()
        self.assertEqual(
            [win.manualStationsTable.item(r, 3).text() for r in range(3)],
            ["260.00", "500.00", "370.00"],
        )
        self.assertEqual(
            [win.manualStationsTable.item(r, 2).text() for r in range(3)],
            ["+260.0", "+240.0", "-130.0"],
        )
        win.manualStationsTable.item(1, 3).setText("510")
        self.app.processEvents()

        with tempfile.TemporaryDirectory() as tmp:
            raw_json = Path(tmp) / "camera_only_raw.json"
            out_yaml = Path(tmp) / "camera_only_calib.yaml"
            win.calibOutEdit.setText(str(out_yaml))
            win.solveManualBtn.click()
            self.app.processEvents()

            self.assertTrue(out_yaml.is_file())
            loaded_yaml = load_calib_yaml(out_yaml)
            self.assertEqual(loaded_yaml["distance_source_mode"], "measured_per_station")
            self.assertAlmostEqual(loaded_yaml["s_ground_mm"], 128.5, places=3)
            self.assertAlmostEqual(loaded_yaml["board_thickness_mm"], 2.5, places=3)
            self.assertEqual(loaded_yaml["ref_corner"], {"row": 1, "col": 5})
            self.assertAlmostEqual(loaded_yaml["ref_offset_y_mm"], 10.0, places=3)
            self.assertAlmostEqual(loaded_yaml["optical_scale_vs_measured"], 1.0, delta=0.04)
            self.assertLess(loaded_yaml["residual_rms_3d_mm"], 5.0)

            # Save raw JSON, disconnect camera, reset parameters, clear table, then restore completely offline
            win.save_raw_stations_file(raw_json)
            win.connectCamBtn.click()
            self.app.processEvents()
            self.assertFalse(win._cam_connected)
            self.assertFalse(win._connected)

            win.sGroundSpin.setValue(99.0)
            win.boardThickSpin.setValue(0.0)
            win.refRowSpin.setValue(0)
            win.refColSpin.setValue(7)
            win.refOffsetYSpin.setValue(0.0)
            win.clearStationsBtn.click()

            win.load_raw_stations_file(raw_json)
            self.assertEqual(win.manualStationsTable.rowCount(), 3)
            self.assertAlmostEqual(win.sGroundSpin.value(), 128.5, places=2)
            self.assertAlmostEqual(win.boardThickSpin.value(), 2.5, places=2)
            self.assertEqual(win.refRowSpin.value(), 1)
            self.assertEqual(win.refColSpin.value(), 5)
            self.assertAlmostEqual(win.refOffsetYSpin.value(), 10.0, places=2)

    def test_gui_board_target_click_and_longitudinal_x_move_and_manual_distance(self) -> None:
        from hand_eye_calibration.adapters import make_gp290_default_extrinsics

        win = self._new_window(mock_default=True, theme="dark")
        win.resize(1520, 920)
        win.show()
        self.app.processEvents()

        # Connect Mock hardware & camera separately and verify canvas image inverse mapping
        win.connectBtn.click()
        win.connectCamBtn.click()
        self.app.processEvents()
        self.assertTrue(win.videoCanvas.has_pixmap())

        true_T = make_gp290_default_extrinsics(
            pitch_down_deg=40.0, yaw_deg=-1.0, roll_deg=1.0, t_c2v_mm=(-240.0, 10.0, 450.0)
        )
        calib = {
            "T_C2V": true_T.tolist(),
            "s_ground_mm": 120.0,
            "odom_slip_scale": 0.96,
            "odom_slip_scale_source": "odom_vs_optical_regression",
            "board_thickness_mm": 0.0,
            "mount_euler_deg": {"pitch_down_deg": 40.0, "yaw_deg": -1.0, "roll_deg": 1.0},
            "so3_check": {"det": 1.0},
        }
        win._apply_loaded_calib(calib)
        win._populate_calib_diagnostics(calib)
        win.chassisDistScaleSpin.setValue(0.96)

        # Move rover backward to -220 mm, refresh preview so board corners are cached
        win.chassis_backend.true_x_mm = -220.0
        win.chassis_backend.true_y_mm = 15.0
        win.chassis_backend.zero_odom()
        win.capture_preview_once()
        self.app.processEvents()

        with win._preview_lock:
            grid = win._latest_preview_grid.copy()
        # Corner (row=2, col=5) -> X_O = +40.0 mm => dx from -220 mm should be +260.0 mm
        u25, v25 = float(grid[2, 5, 0]), float(grid[2, 5, 1])
        rect = win.videoCanvas._draw_rect or win.videoCanvas._compute_draw_rect()
        ow, oh = win.videoCanvas._orig_size
        x_w = rect[0] + u25 * (rect[2] / ow)
        y_w = rect[1] + v25 * (rect[3] / oh)
        mapped = win.videoCanvas.map_widget_pos_to_image_uv(x_w, y_w)
        self.assertIsNotNone(mapped)
        self.assertAlmostEqual(mapped[0], u25, delta=1.5)
        self.assertAlmostEqual(mapped[1], v25, delta=1.5)
        # Click outside letterbox returns None
        self.assertIsNone(win.videoCanvas.map_widget_pos_to_image_uv(-5.0, -5.0))

        # Simulate mouse left-click on VideoCanvasLabel -> snaps to corner (2, 5) & fills dxSpin
        win.leftTabs.setCurrentIndex(1)
        win.targetSnapCornerCheck.setChecked(True)
        QTest.mouseClick(win.videoCanvas, Qt.LeftButton, Qt.NoModifier, QPoint(int(round(x_w)), int(round(y_w))))
        self.app.processEvents()
        self.assertEqual(win.targetRowSpin.value(), 2)
        self.assertEqual(win.targetColSpin.value(), 5)
        self.assertAlmostEqual(win.targetMoveDxSpin.value(), 260.0, delta=3.0)
        self.assertIn("(r2,c5)", win.selectedTargetInfoLbl.text())

        # Execute Mode 0: distance_only longitudinal move to (row=2, col=5) -> X_O ≈ +40 mm, Z untouched!
        win.targetMoveModeCombo.setCurrentIndex(0)
        win.targetMoveSpeedSpin.setValue(35.0)
        win.moveToTargetXBtn.click()
        self._wait_idle(win, timeout_s=30.0)
        self.assertAlmostEqual(win.chassis_backend.true_x_mm, 40.0, delta=3.0)
        self.assertAlmostEqual(win.chassis_backend.true_y_mm, 15.0, delta=0.5)
        self.assertAlmostEqual(win.pen_backend.z_mm, 0.0, delta=0.1)
        self.assertEqual(len(win.pen_backend.motion_log), 0)

        # Reset rover to -200 mm and execute Mode 1: visual_x_closed_loop (select corner row=1, col=7 -> X_O=+20 mm)
        win.chassis_backend.true_x_mm = -200.0
        win.chassis_backend.true_y_mm = 18.0
        win.chassis_backend.true_yaw_rad = 0.0
        win.chassis_backend.zero_odom()
        win.capture_preview_once()
        win.targetRowSpin.setValue(1)
        win.targetColSpin.setValue(7)
        win.pickCornerTargetBtn.click()
        win.targetMoveModeCombo.setCurrentIndex(1)
        win.targetMoveSpeedSpin.setValue(50.0)
        win.moveToTargetXBtn.click()
        self._wait_idle(win, timeout_s=45.0)
        self.assertAlmostEqual(win.chassis_backend.true_x_mm, 20.0, delta=3.0)
        self.assertEqual(len(win.pen_backend.motion_log), 0)

        # Verify Tab 3 dedicated Speed (Fwd/Bwd independent) + Total Displacement panel
        win.leftTabs.setCurrentIndex(2)
        x0 = win.chassis_backend.true_x_mm
        win.manFwdSpeedSpin.setValue(40.0)
        win.manBwdSpeedSpin.setValue(15.0)
        win.manDistSpin.setValue(120.0)
        win.chassis_backend.command_history.clear()
        win.manMoveFwdDistBtn.click()
        self._wait_idle(win, timeout_s=20.0)
        self.assertAlmostEqual(win.chassis_backend.true_x_mm, x0 + 120.0, delta=3.0)
        self.assertEqual(win.manDistProgressBar.value(), 100)
        self.assertIn("定距完成", win.manDistStatusLbl.text())
        self.assertTrue(any(abs(vx - 0.040) < 1e-6 for vx, _ in win.chassis_backend.command_history))

        win.chassis_backend.command_history.clear()
        win.manMoveBwdDistBtn.click()
        self._wait_idle(win, timeout_s=25.0)
        self.assertAlmostEqual(win.chassis_backend.true_x_mm, x0, delta=3.0)
        self.assertEqual(win.manDistProgressBar.value(), 100)
        self.assertTrue(any(abs(vx + 0.015) < 1e-6 for vx, _ in win.chassis_backend.command_history))
        self.assertTrue(all(abs(vx) <= 0.015 + 1e-6 for vx, _ in win.chassis_backend.command_history))

        # Return-to-origin (X -> 0): zero odom at current spot, step +50 mm, then click Return Zero
        win.manZeroOdomBtn.click()
        self.app.processEvents()
        win.manFwdSpeedSpin.setValue(30.0)
        win.manDistSpin.setValue(50.0)
        win.manMoveFwdDistBtn.click()
        self._wait_idle(win, timeout_s=20.0)
        self.assertAlmostEqual(win.chassis_ad.get_odom_state().x_mm, 50.0, delta=2.5)

        win.manReturnZeroBtn.click()
        self._wait_idle(win, timeout_s=20.0)
        self.assertAlmostEqual(win.chassis_ad.get_odom_state().x_mm, 0.0, delta=2.5)
        self.assertTrue(all(abs(wz) < 1e-9 for _, wz in win.chassis_backend.command_history))

    def test_gui_independent_hardware_and_camera_connections(self) -> None:
        from unittest.mock import patch
        from hand_eye_calibration.adapters import SyntheticChessboardCamera, make_gp290_default_extrinsics

        win = self._new_window(mock_default=True, theme="dark")
        win.resize(1440, 880)
        win.show()
        self.app.processEvents()

        # 1. Connect ONLY hardware (chassis + Z-axis) without opening camera
        win.connectBtn.click()
        self.app.processEvents()
        self.assertTrue(win._hw_connected)
        self.assertFalse(win._cam_connected)
        self.assertTrue(win._connected)
        self.assertEqual(win.connectBtn.text(), "断开底盘/Z轴")
        self.assertEqual(win.connectCamBtn.text(), "连接相机")
        self.assertFalse(win.videoCanvas.has_pixmap())
        self.assertEqual(win.tileVisionVal.text(), "相机未连接")
        self.assertFalse(win.captureStationBtn.isEnabled())
        self.assertFalse(win.startCalibBtn.isEnabled())
        self.assertFalse(win.imuCalibBtn.isEnabled())
        self.assertTrue(win.manMoveFwdDistBtn.isEnabled())
        self.assertTrue(win.homeTopBtn.isEnabled())

        # Fixed-distance chassis movement works smoothly even when camera is disconnected
        win.leftTabs.setCurrentIndex(2)
        win.chassisDistScaleSpin.setValue(0.96)
        win.manFwdSpeedSpin.setValue(40.0)
        win.manDistSpin.setValue(50.0)
        win.manMoveFwdDistBtn.click()
        self._wait_idle(win, timeout_s=15.0)
        self.assertAlmostEqual(win.chassis_backend.true_x_mm, 50.0, delta=2.5)
        self.assertAlmostEqual(win.chassis_ad.get_odom_state().x_mm, 50.0, delta=2.5)

        # 2. Connect camera while hardware stays connected -> live preview + IMU attached dynamically
        win.chassis_backend.true_x_mm = -220.0
        win.chassis_backend.zero_odom()
        win.connectCamBtn.click()
        self.app.processEvents()
        self.assertTrue(win._hw_connected)
        self.assertTrue(win._cam_connected)
        self.assertEqual(win.connectCamBtn.text(), "断开相机")
        self.assertTrue(win.videoCanvas.has_pixmap())
        self.assertIs(win.chassis_ad.imu_heading, win.imu_backend)
        self.assertTrue(win.captureStationBtn.isEnabled())
        self.assertTrue(win.startCalibBtn.isEnabled())
        self.assertTrue(win.startPenBtn.isEnabled())
        self.assertTrue(win.imuCalibBtn.isEnabled())

        # 3. Disconnect ONLY camera -> hardware remains alive and usable, IMU detached
        win.connectCamBtn.click()
        self.app.processEvents()
        self.assertFalse(win._cam_connected)
        self.assertTrue(win._hw_connected)
        self.assertFalse(win.videoCanvas.has_pixmap())
        self.assertIsNone(win.cam_backend)
        self.assertIsNone(win.imu_backend)
        self.assertIsNone(win.chassis_ad.imu_heading)
        self.assertEqual(win.tileVisionVal.text(), "相机未连接")
        self.assertTrue(win.manMoveFwdDistBtn.isEnabled())

        # 4. Disconnect hardware, then reconnect in REVERSE order: Camera FIRST -> Hardware SECOND
        win.connectBtn.click()
        self.app.processEvents()
        self.assertFalse(win._connected)

        win.connectCamBtn.click()
        self.app.processEvents()
        self.assertTrue(win._cam_connected)
        self.assertFalse(win._hw_connected)
        self.assertTrue(win.videoCanvas.has_pixmap())
        self.assertFalse(win.manMoveFwdDistBtn.isEnabled())
        self.assertTrue(win.captureStationBtn.isEnabled())

        win.connectBtn.click()
        self.app.processEvents()
        self.assertTrue(win._hw_connected)
        self.assertTrue(win._cam_connected)
        self.assertIs(win.chassis_ad.imu_heading, win.imu_backend)
        # Moving chassis dynamically updates the already-connected Mock camera pose
        win.chassis_backend.true_x_mm = -220.0
        win.chassis_backend.zero_odom()
        win.capture_preview_once()
        self.app.processEvents()
        with win._preview_lock:
            self.assertIsNotNone(win._latest_preview_grid)

        # 5. Disconnect ONLY hardware while camera continues streaming
        win.connectBtn.click()
        self.app.processEvents()
        self.assertFalse(win._hw_connected)
        self.assertTrue(win._cam_connected)
        self.assertTrue(win.videoCanvas.has_pixmap())
        self.assertTrue(win.captureStationBtn.isEnabled())
        self.assertFalse(win.manMoveFwdDistBtn.isEnabled())

        win.connectCamBtn.click()
        self.app.processEvents()
        self.assertFalse(win._connected)

        # 6. Non-Mock camera-only leaves serial port selectors enabled so user can add COM9/COM5 later
        win.mockCheck.setChecked(False)
        self.app.processEvents()

        def _fake_rs_cam(**_kwargs):
            return SyntheticChessboardCamera(
                T_C2V=make_gp290_default_extrinsics(),
                pose_provider=lambda: (-320.0, 0.0, 0.0),
            )

        with (
            patch("hand_eye_calibration.gui_app.RealSenseRGBDCamera", _fake_rs_cam),
            patch("hand_eye_calibration.gui_app.D455fImuHeadingAdapter", side_effect=RuntimeError("no imu")),
        ):
            win.connectCamBtn.click()
            self.app.processEvents()

        self.assertTrue(win._cam_connected)
        self.assertFalse(win._hw_connected)
        self.assertFalse(win.mockCheck.isEnabled())
        self.assertTrue(win.chassisPortCombo.isEnabled())
        self.assertTrue(win.penPortCombo.isEnabled())
        self.assertTrue(win.refreshPortsBtn.isEnabled())

        win.connectCamBtn.click()
        self.app.processEvents()
        self.assertTrue(win.mockCheck.isEnabled())

    def test_gui_four_step_board_target_xyz_and_longitudinal_move(self) -> None:
        from hand_eye_calibration.adapters import make_gp290_default_extrinsics

        win = self._new_window(mock_default=True, theme="dark")
        win.resize(1520, 920)
        win.show()
        self.app.processEvents()

        win.connectBtn.click()
        win.connectCamBtn.click()
        self.app.processEvents()

        true_T = make_gp290_default_extrinsics(
            pitch_down_deg=40.0, yaw_deg=-1.0, roll_deg=1.0, t_c2v_mm=(-240.0, 10.0, 450.0)
        )
        calib = {
            "T_C2V": true_T.tolist(),
            "s_ground_mm": 120.0,
            "odom_slip_scale": 0.96,
            "odom_slip_scale_source": "odom_vs_optical_regression",
            "board_thickness_mm": 0.0,
            "mount_euler_deg": {"pitch_down_deg": 40.0, "yaw_deg": -1.0, "roll_deg": 1.0},
            "so3_check": {"det": 1.0},
        }
        win._apply_loaded_calib(calib)
        win._populate_calib_diagnostics(calib)

        win.chassis_backend.true_x_mm = -230.0
        win.chassis_backend.true_y_mm = 12.0
        win.chassis_backend.zero_odom()
        win.leftTabs.setCurrentIndex(1)
        self.app.processEvents()

        # Step 1: Recognize board
        win.detectBoardBtn.click()
        self.app.processEvents()
        self.assertIsNotNone(win._recognized_board)
        self.assertIn("88角点", win.boardDetectStatusLbl.text())
        self.assertIn("BOARD_DETECT", win.logEdit.toPlainText())

        # Step 2: Select target corner (row=1, col=4) -> X_O = +20.0 mm => dx ≈ +250.0 mm
        win.targetRowSpin.setValue(1)
        win.targetColSpin.setValue(4)
        win.pickCornerTargetBtn.click()
        self.app.processEvents()
        self.assertIn("(r1,c4)", win.selectedTargetInfoLbl.text())

        # Step 3: Verify XYZ printout + switch between ray_plane and rgbd_3d
        xyz_txt_ray = win.targetXyzResultLbl.text()
        self.assertIn("相机系 {C}", xyz_txt_ray)
        self.assertIn("探头系 {V}", xyz_txt_ray)
        self.assertIn("底盘纵向指令", xyz_txt_ray)
        self.assertAlmostEqual(win.targetMoveDxSpin.value(), 250.0, delta=3.0)

        win.targetXyzSourceCombo.setCurrentIndex(1)
        self.app.processEvents()
        self.assertIn("RGB-D 3D", win.targetXyzResultLbl.text())
        self.assertAlmostEqual(win.targetMoveDxSpin.value(), 250.0, delta=6.0)

        win.targetXyzSourceCombo.setCurrentIndex(0)
        win.calcTargetXyzBtn.click()
        self.app.processEvents()
        self.assertIn("射线交板面", win.targetXyzResultLbl.text())
        self.assertAlmostEqual(win.targetMoveDxSpin.value(), 250.0, delta=3.0)

        # Step 4: Execute chassis longitudinal move (X-only, Z untouched)
        win.targetMoveModeCombo.setCurrentIndex(0)
        win.targetMoveSpeedSpin.setValue(40.0)
        self.assertTrue(win.targetMoveStopBtn.isEnabled())
        win.chassis_backend.command_history.clear()
        win.moveToTargetXBtn.click()
        self._wait_idle(win, timeout_s=30.0)

        self.assertEqual(win.targetMoveProgressBar.value(), 100)
        self.assertIn("数据源", win.targetMoveStatusLbl.text())
        self.assertIn("耗时", win.targetMoveStatusLbl.text())
        self.assertAlmostEqual(win.chassis_backend.true_x_mm, 20.0, delta=3.0)
        self.assertAlmostEqual(win.chassis_backend.true_y_mm, 12.0, delta=0.5)
        self.assertTrue(all(abs(wz) < 1e-9 for _, wz in win.chassis_backend.command_history))
        self.assertAlmostEqual(win.pen_backend.z_mm, 0.0, delta=0.1)
        self.assertEqual(len(win.pen_backend.motion_log), 0)

    def test_gui_partial_wheel_sdo_warning_tile_and_recovery(self) -> None:
        from hand_eye_calibration.adapters import ChassisOdomState

        win = self._new_window(mock_default=True, theme="dark")
        win.resize(1360, 820)
        win.show()
        self.app.processEvents()

        win.connectBtn.click()
        self.app.processEvents()

        stale_state = [True]

        class _PartialWheelAdapterStub:
            def get_odom_state(self) -> ChassisOdomState:
                if stale_state[0]:
                    return ChassisOdomState(
                        x_mm=12.3,
                        y_mm=0.0,
                        yaw_rad=0.0,
                        cumulative_mm=12.3,
                        vx_mm_s=20.0,
                        wz_rad_s=0.0,
                        stationary=False,
                        valid=True,
                        timestamp_s=time.monotonic(),
                        odom_source="sdo_velocity_partial",
                        stale_wheels=("D",),
                    )
                return ChassisOdomState(
                    x_mm=20.0,
                    y_mm=0.0,
                    yaw_rad=0.0,
                    cumulative_mm=20.0,
                    vx_mm_s=0.0,
                    wz_rad_s=0.0,
                    stationary=True,
                    valid=True,
                    timestamp_s=time.monotonic(),
                    odom_source="sdo_velocity",
                    stale_wheels=(),
                )

        win.chassis_ad = _PartialWheelAdapterStub()  # type: ignore[assignment]
        win._on_telemetry_tick()
        self.assertIn("缺D轮", win.tileChassisVal.text())
        self.assertIn("已自动切换至左右平衡余轮 SDO 0.1rpm", win.logEdit.toPlainText())

        log_len_before = len(win.logEdit.toPlainText())
        win._on_telemetry_tick()
        self.assertEqual(len(win.logEdit.toPlainText()), log_len_before)

        stale_state[0] = False
        win._on_telemetry_tick()
        self.assertNotIn("缺", win.tileChassisVal.text())
        self.assertIn("四轮 CAN SDO 已全部恢复在线", win.logEdit.toPlainText())


if __name__ == "__main__":
    unittest.main()

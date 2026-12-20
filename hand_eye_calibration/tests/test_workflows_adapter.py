# -*- coding: utf-8 -*-
"""Offline unit and end-to-end tests for Functions 1-4 & lightweight hardware Adapters."""

from __future__ import annotations

import ast
import math
from pathlib import Path
import struct
import sys
import tempfile
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import cv2
import numpy as np
import serial

PROJECT_ROOT = Path(__file__).resolve().parents[2]
for p in (str(PROJECT_ROOT), str(PROJECT_ROOT / "pen")):
    if p not in sys.path:
        sys.path.insert(0, p)

from hand_eye_calibration import calibration_workflow, visual_penetration_workflow
import hand_eye_calibration.hardware_interfaces as hw_if
from can_sdo_feedback import OBJECTS as SDO_OBJECTS, crc16_ccitt
from hand_eye_calibration.adapters import (
    CameraAdapter,
    ChassisAdapter,
    GuardedChassisController,
    GuardedPenController,
    PenetrometerAdapter,
    SafetyInterlockError,
    SafetyInterlockGuard,
    SyntheticChessboardCamera,
    auto_resolve_hardware_ports,
    make_gp290_default_extrinsics,
    resolve_interactive_limit_mode,
)
from hand_eye_calibration.calibration_workflow import (
    MountAChessboardCalibConfig,
    SemiAutoCalibrationWorkflow,
    detect_and_reorder_chessboard_11x8,
    load_calib_yaml,
    load_raw_stations_json,
    sample_chessboard_station_10frames,
    save_raw_stations_json,
    solve_mount_a_chessboard_extrinsics,
)
from hand_eye_calibration.geometry_utils import make_mount_a_rotation_from_euler_deg, make_se3, transform_points
from hand_eye_calibration.hardware_interfaces import (
    ChassisBridge,
    MockChassisBridge,
    MockZAxisAdapter,
    RS485ZAxisAdapter,
    RealSenseRGBDCamera,
)
from hand_eye_calibration.visual_penetration_workflow import (
    LongitudinalPositioningConfig,
    LongitudinalTargetPositioningWorkflow,
    VisualGuidedPenetrationWorkflow,
    VisualPenetrationConfig,
    compute_board_target_in_vehicle,
    compute_target_xyz_and_chassis_displacement,
    detect_calibration_board_in_frame,
    select_board_target,
)
from penetration_motor_control import PenetrationMotorController


class _FakePenComm:
    """Minimal fake Modbus comm matching `PenetrationMotorController`."""

    def __init__(self) -> None:
        self.pulses = 0
        self.last_speed_rpm = 0
        self.writes: list[tuple] = []

    def write_register(self, address: int, value: int, functioncode: int = 6) -> None:
        self.writes.append(("write_register", address, value))

    def write_registers(self, address: int, values: list[int]) -> None:
        self.writes.append(("write_registers", address, list(values)))
        if address == 0x0030 and len(values) >= 6:
            raw_spd = values[3]
            self.last_speed_rpm = raw_spd - (1 << 16) if raw_spd & 0x8000 else raw_spd
            raw_pos = (values[5] << 16) | values[4]
            delta = raw_pos - (1 << 32) if raw_pos & 0x80000000 else raw_pos
            self.pulses += delta

    def read_register(self, address: int, functioncode: int = 3) -> int:
        return 1

    def read_registers(self, address: int, count: int, functioncode: int = 3) -> list[int]:
        raw = self.pulses & 0xFFFFFFFF
        return [raw & 0xFFFF, (raw >> 16) & 0xFFFF]


class TestWorkflowsAndAdapters(unittest.TestCase):
    def test_function1_bidirectional_interlock_and_vision_freeze_decorators(self) -> None:
        chassis_be = MockChassisBridge()
        chassis_be.open()
        pen_be = MockZAxisAdapter(initial_z_mm=0.0)
        pen_be.open()
        step_hook = lambda dt: (chassis_be.step(dt), pen_be.step(dt))

        chassis_ad = ChassisAdapter(chassis_be, step_hook=step_hook)
        pen_ad = PenetrometerAdapter(pen_be, limit_mode="mock", step_hook=step_hook)
        guard = SafetyInterlockGuard(chassis_ad, pen_ad, top_safe_tol_mm=0.5)
        g_chassis = GuardedChassisController(chassis_ad, guard)
        g_pen = GuardedPenController(pen_ad, guard)

        # 1. Pen at top safe -> chassis move allowed
        g_chassis.move_linear_distance_mm(-20.0, speed_mm_s=35.0)
        self.assertAlmostEqual(chassis_be.true_x_mm, -20.0, delta=2.0)

        # 2. Moving chassis -> pen descent MUST be rejected
        chassis_be.send_velocity(0.05, 0.0)
        with self.assertRaises(SafetyInterlockError):
            g_pen.jog_step_mm(0.5, speed_mm_s=3.0)
        self.assertFalse(guard.vision_frozen)

        # 3. Brake chassis -> pen descent allowed AND vision_frozen becomes True automatically
        g_chassis.brake_and_lock(settle_s=0.1)
        pos = g_pen.jog_step_mm(0.5, speed_mm_s=3.0)
        self.assertAlmostEqual(pos, 0.5, delta=0.1)
        self.assertTrue(guard.vision_frozen)

        # 4. Move past 0.5 mm -> chassis move MUST be blocked even if upper switch were forced
        g_pen.move_to_position_mm(5.0, speed_mm_s=10.0)
        with self.assertRaises(SafetyInterlockError):
            g_chassis.move_linear_distance_mm(-50.0, speed_mm_s=35.0)
        with self.assertRaises(SafetyInterlockError):
            g_chassis.set_velocity_mm_s(30.0, 0.0)

        # Zero velocity stop remains allowed even while pen is down
        g_chassis.set_velocity_mm_s(0.0, 0.0)

        # 5. Home back to top -> upper limit confirmed & vision_frozen cleared
        status = g_pen.home_to_top(speed_mm_s=35.0)
        self.assertTrue(status.upper_limit_triggered)
        self.assertAlmostEqual(status.position_mm, 0.0, delta=0.2)
        self.assertFalse(guard.vision_frozen)

        # 6. Chassis move works again
        g_chassis.set_velocity_mm_s(-20.0, 0.0)
        g_chassis.brake_and_lock(settle_s=0.05)

    def test_penetrometer_adapter_clamps_real_controller_speed_ceiling(self) -> None:
        fake_comm = _FakePenComm()
        ctrl = PenetrationMotorController(fake_comm)
        pen_ad = PenetrometerAdapter(
            ctrl,
            limit_mode="encoder_and_di",
            upper_limit_reader=lambda: fake_comm.pulses == 0,
            step_hook=lambda _dt: None,
        )
        self.assertEqual(pen_ad.driver_max_speed_mm_s, 10.0)
        # Request 40.0 mm/s (would exceed 3000 RPM in PenetrationMotorController without adapter clamp)
        z_final = pen_ad.move_to_position_mm(15.0, speed_mm_s=40.0)
        self.assertAlmostEqual(z_final, 15.0, delta=0.1)
        self.assertEqual(abs(fake_comm.last_speed_rpm), 3000)
        self.assertEqual(len(pen_ad.speed_clamp_events), 1)
        self.assertEqual(pen_ad.speed_clamp_events[0]["clamped_mm_s"], 10.0)

    def test_gp290_chessboard_canonical_reordering_all_orientations(self) -> None:
        T_true = make_gp290_default_extrinsics()
        cam = SyntheticChessboardCamera(T_C2V=T_true, pose_provider=lambda: (-300.0, 0.0, 0.0))
        fr = cam.read_aligned_frame()

        # Test upright and 180-degree rotated images
        for rot_img in (fr.color_bgr, cv2.rotate(fr.color_bgr, cv2.ROTATE_180)):
            det = detect_and_reorder_chessboard_11x8(rot_img, cols=11, rows=8)
            self.assertIsNotNone(det)
            grid, flat = det
            self.assertEqual(grid.shape, (8, 11, 2))
            self.assertEqual(flat.shape, (88, 2))
            # Verify bottom -> top (row 0 has larger image y than row 7)
            self.assertGreater(float(np.mean(grid[0, :, 1])), float(np.mean(grid[-1, :, 1])))
            # Verify left -> right (col 0 has smaller image x than col 10)
            self.assertLess(float(np.mean(grid[:, 0, 0])), float(np.mean(grid[:, -1, 0])))

    def test_function2_and_function3_touch_off_hover_and_3stop_calib(self) -> None:
        # Ensure solve_mount_a_chessboard_extrinsics never calls cv2.calibrateHandEye
        wf_src = (PROJECT_ROOT / "hand_eye_calibration" / "calibration_workflow.py").read_text(
            encoding="utf-8"
        )
        self.assertNotIn("calibrateHandEye", wf_src)
        ast.parse(wf_src)

        true_R = make_mount_a_rotation_from_euler_deg(40.0, yaw_deg=-1.5, roll_deg=1.0)
        true_t = np.array([-240.0, 12.0, 450.0], dtype=np.float64)
        true_T = make_se3(true_R, true_t)
        true_scale = 0.94
        board_thick = 3.0

        chassis_be = MockChassisBridge(true_odom_scale=true_scale, reported_odom_scale=1.0)
        chassis_be.open()
        pen_be = MockZAxisAdapter(initial_z_mm=0.0)
        pen_be.open()
        cam_be = SyntheticChessboardCamera(
            board_thickness_mm=board_thick,
            T_C2V=true_T,
            pose_provider=chassis_be.get_true_pose,
            depth_noise_std_mm=0.35,
        )
        step_hook = lambda dt: (chassis_be.step(dt), pen_be.step(dt))

        chassis_ad = ChassisAdapter(chassis_be, step_hook=step_hook)
        pen_ad = PenetrometerAdapter(pen_be, limit_mode="mock", step_hook=step_hook)
        cam_ad = CameraAdapter(cam_be)
        guard = SafetyInterlockGuard(chassis_ad, pen_ad)
        cfg = MountAChessboardCalibConfig(board_thickness_mm=board_thick, settle_s=0.1)

        wf = SemiAutoCalibrationWorkflow(
            chassis=GuardedChassisController(chassis_ad, guard),
            pen=GuardedPenController(pen_ad, guard),
            camera=cam_ad,
            guard=guard,
            cfg=cfg,
            step_hook=step_hook,
        )

        # Simulate Function 2: interactive jog down 0.5 mm x 4 -> 2.0 mm? Wait >5 mm required for touch-off:
        # Step size 20 mm x 6 = 120 mm, then 0.5 mm x 2 = 121.0 mm
        jog_cmds = iter(["step 20", "", "", "", "", "", "", "step 0.5", "", "", "ok"])
        s_ground = wf.run_z_touch_ground(input_fn=lambda _p: next(jog_cmds))
        self.assertAlmostEqual(s_ground, 121.0, delta=0.3)
        self.assertTrue(guard.vision_frozen)

        hover_info = wf.run_board_alignment_hover(s_ground, confirm_fn=lambda _p: "")
        self.assertAlmostEqual(hover_info["hover_actual_mm"], 121.0 - 1.5, delta=0.35)
        self.assertTrue(hover_info["vision_frozen_during_hover"])
        self.assertFalse(guard.vision_frozen)
        self.assertAlmostEqual(pen_be.z_mm, 0.0, delta=0.2)

        # Simulate Function 3: 3-stop reverse with ruler d1_mm input at Station 1
        def _station_input(prompt: str) -> str:
            if "d1_mm" in prompt:
                return f"{-chassis_be.true_x_mm:.2f}"
            return ""

        stations = wf.run_auto_reverse_sampling(input_fn=_station_input)
        self.assertEqual(len(stations), 3)
        for st in stations:
            self.assertTrue(st["geometry_valid"], f"Geometry check failed: {st}")
            self.assertAlmostEqual(st["row0_3d_dist_mm"], 200.0, delta=3.0)
            self.assertAlmostEqual(st["col0_3d_dist_mm"], 140.0, delta=3.0)

        res = solve_mount_a_chessboard_extrinsics(stations, cfg, s_ground_mm=s_ground)
        T_est = np.asarray(res["T_C2V"], dtype=np.float64)
        R_err_mat = T_est[:3, :3] @ true_R.T
        rot_err_deg = float(np.degrees(np.arccos(max(-1.0, min(1.0, (np.trace(R_err_mat) - 1.0) / 2.0)))))
        trans_err_mm = float(np.linalg.norm(T_est[:3, 3] - true_t))

        self.assertAlmostEqual(res["so3_check"]["det"], 1.0, places=7)
        self.assertLess(rot_err_deg, 0.4)
        self.assertLess(trans_err_mm, 4.0)
        self.assertAlmostEqual(res["odom_slip_scale"], true_scale, delta=0.02)
        self.assertFalse(res["yaw_drift_warning"])
        self.assertLess(res["max_yaw_drift_deg"], 1.0)

        with tempfile.TemporaryDirectory() as tmp:
            yaml_p = Path(tmp) / "calib_mount_a.yaml"
            from hand_eye_calibration.calibration_workflow import save_calib_yaml

            save_calib_yaml(res, yaml_p)
            loaded = load_calib_yaml(yaml_p)
            np.testing.assert_allclose(loaded["T_C2V"], res["T_C2V"], atol=1e-6)

    def test_yaw_drift_warning_over_1_degree(self) -> None:
        true_T = make_gp290_default_extrinsics()
        cfg = MountAChessboardCalibConfig()
        yaw_seq = [0.0, 0.3, 1.8]  # 1.8 deg drift > 1.0 deg threshold
        stations = []
        for idx, (rev_mm, yaw_deg) in enumerate(zip([250.0, 390.0, 530.0], yaw_seq), start=1):
            cam = SyntheticChessboardCamera(
                T_C2V=true_T,
                pose_provider=lambda r=rev_mm, y=yaw_deg: (-r, 0.0, np.radians(y)),
            )
            st = {
                "station_idx": idx,
                "reverse_odom_mm": rev_mm,
                "d1_ruler_mm": None,
            }
            from hand_eye_calibration.calibration_workflow import sample_chessboard_station_10frames

            st.update(sample_chessboard_station_10frames(CameraAdapter(cam), cfg))
            stations.append(st)

        res = solve_mount_a_chessboard_extrinsics(stations, cfg, s_ground_mm=120.0)
        self.assertGreater(res["max_yaw_drift_deg"], 1.0)
        self.assertTrue(res["yaw_drift_warning"])

    def test_function4_occlusion_guard_blind_latch_verify_and_work_modes(self) -> None:
        true_T = make_gp290_default_extrinsics()
        calib = {
            "T_C2V": true_T.tolist(),
            "s_ground_mm": 120.0,
            "odom_slip_scale": 0.96,
            "board_thickness_mm": 0.0,
        }

        # A. ±10.0 mm foreign-object height occlusion guard
        chassis_occ = MockChassisBridge(initial_x_mm=-400.0)
        chassis_occ.open()
        pen_occ = MockZAxisAdapter(initial_z_mm=0.0)
        pen_occ.open()
        cam_occ = SyntheticChessboardCamera(
            T_C2V=true_T, pose_provider=chassis_occ.get_true_pose, anomaly_height_mm=16.0
        )
        hook_occ = lambda dt: (chassis_occ.step(dt), pen_occ.step(dt))
        c_ad_occ = ChassisAdapter(chassis_occ, step_hook=hook_occ)
        p_ad_occ = PenetrometerAdapter(pen_occ, limit_mode="mock", step_hook=hook_occ)
        guard_occ = SafetyInterlockGuard(c_ad_occ, p_ad_occ)
        wf_occ = VisualGuidedPenetrationWorkflow(
            calib_data=calib,
            chassis=GuardedChassisController(c_ad_occ, guard_occ),
            pen=GuardedPenController(p_ad_occ, guard_occ),
            camera=CameraAdapter(cam_occ),
            guard=guard_occ,
            cfg=VisualPenetrationConfig(mode="verify", target_depth_mm=-2.0),
            step_hook=hook_occ,
        )
        with self.assertRaisesRegex(RuntimeError, "occlusion guard"):
            wf_occ.run()
        self.assertGreaterEqual(len(wf_occ.anomaly_events), 3)

        # B. Verify mode (-2.0 mm hover) + segmented speed + blind-zone move_linear_distance_mm
        chassis_v = MockChassisBridge(
            initial_x_mm=-420.0,
            initial_y_mm=18.0,
            initial_yaw_rad=0.02,
            true_odom_scale=0.96,
            reported_odom_scale=0.96,
        )
        chassis_v.open()
        pen_v = MockZAxisAdapter(initial_z_mm=0.0)
        pen_v.open()
        cam_v = SyntheticChessboardCamera(
            T_C2V=true_T, pose_provider=chassis_v.get_true_pose, depth_noise_std_mm=0.3
        )

        def _step_and_blind(dt: float) -> None:
            chassis_v.step(dt)
            pen_v.step(dt)
            # Trigger visual blind-zone occlusion once rover gets within 95 mm of C7
            if chassis_v.true_x_mm > -95.0:
                cam_v.corrupt_view = True

        c_ad_v = ChassisAdapter(chassis_v, step_hook=_step_and_blind)
        p_ad_v = PenetrometerAdapter(pen_v, limit_mode="mock", step_hook=_step_and_blind)
        guard_v = SafetyInterlockGuard(c_ad_v, p_ad_v)
        hover_seen: list[float] = []
        wf_v = VisualGuidedPenetrationWorkflow(
            calib_data=calib,
            chassis=GuardedChassisController(c_ad_v, guard_v),
            pen=GuardedPenController(p_ad_v, guard_v),
            camera=CameraAdapter(cam_v),
            guard=guard_v,
            cfg=VisualPenetrationConfig(mode="verify", target_depth_mm=-2.0),
            step_hook=_step_and_blind,
        )
        res_v = wf_v.run(hover_confirm_fn=lambda z: hover_seen.append(z))
        self.assertEqual(res_v["status"], "completed")
        self.assertTrue(any(e["regime"] == "FAST_70MM_S" for e in wf_v.approach_log))
        self.assertTrue(any(e["regime"] == "CREEP_20MM_S" for e in wf_v.approach_log))
        self.assertGreaterEqual(len(res_v["blind_moves"]), 1)
        self.assertLess(abs(chassis_v.true_x_mm), 3.0)
        self.assertAlmostEqual(hover_seen[0], 118.0, delta=0.35)
        self.assertAlmostEqual(res_v["plunge"]["clearance_above_ground_mm"], 2.0, delta=0.35)
        self.assertTrue(res_v["plunge"]["vision_frozen_during_plunge"])
        self.assertFalse(res_v["plunge"]["vision_frozen_after_retract"])
        self.assertTrue(res_v["plunge"]["top_upper_limit_triggered"])

        # C. Work mode (+25.0 mm ground penetration + sample callback)
        chassis_w = MockChassisBridge(initial_x_mm=-260.0, true_odom_scale=0.96, reported_odom_scale=0.96)
        chassis_w.open()
        pen_w = MockZAxisAdapter(initial_z_mm=0.0)
        pen_w.open()
        cam_w = SyntheticChessboardCamera(T_C2V=true_T, pose_provider=chassis_w.get_true_pose)
        hook_w = lambda dt: (chassis_w.step(dt), pen_w.step(dt))
        c_ad_w = ChassisAdapter(chassis_w, step_hook=hook_w)
        p_ad_w = PenetrometerAdapter(pen_w, limit_mode="mock", step_hook=hook_w)
        guard_w = SafetyInterlockGuard(c_ad_w, p_ad_w)
        sampled_payloads: list[dict] = []
        wf_w = VisualGuidedPenetrationWorkflow(
            calib_data=calib,
            chassis=GuardedChassisController(c_ad_w, guard_w),
            pen=GuardedPenController(p_ad_w, guard_w),
            camera=CameraAdapter(cam_w),
            guard=guard_w,
            cfg=VisualPenetrationConfig(mode="work", target_depth_mm=25.0),
            step_hook=hook_w,
        )
        res_w = wf_w.run(on_sample_callback=lambda ctx: sampled_payloads.append(ctx) or {"ok": True})
        self.assertEqual(len(sampled_payloads), 1)
        self.assertAlmostEqual(sampled_payloads[0]["actual_z_mm"], 145.0, delta=0.35)
        self.assertAlmostEqual(pen_w.z_mm, 0.0, delta=0.2)
        self.assertFalse(guard_w.vision_frozen)

    def test_auto_resolve_hardware_ports_and_overrides(self) -> None:
        mock_ports = [
            SimpleNamespace(
                device="COM3",
                description="蓝牙链接上的标准串行 (COM3)",
                hwid=r"BTHENUM\{00001101-0000-1000-8000-00805F9B34FB}_LOCALMFG&0000",
                vid=None,
                pid=None,
                serial_number="",
            ),
            SimpleNamespace(
                device="COM4",
                description="蓝牙链接上的标准串行 (COM4)",
                hwid=r"BTHENUM\{00001101-0000-1000-8000-00805F9B34FB}_VID&0001027D",
                vid=None,
                pid=None,
                serial_number="",
            ),
            SimpleNamespace(
                device="COM8",
                description="USB-Enhanced-SERIAL-C CH344 (COM8)",
                hwid="USB VID:PID=1A86:55D5 SER=0123456789 LOCATION=1-5.3:x.4",
                vid=0x1A86,
                pid=0x55D5,
                serial_number="0123456789",
            ),
            SimpleNamespace(
                device="COM5",
                description="USB-Enhanced-SERIAL-B CH344 (COM5)",
                hwid="USB VID:PID=1A86:55D5 SER=0123456789 LOCATION=1-5.3:x.2",
                vid=0x1A86,
                pid=0x55D5,
                serial_number="0123456789",
            ),
            SimpleNamespace(
                device="COM9",
                description="USB-Enhanced-SERIAL CH9102 (COM9)",
                hwid="USB VID:PID=1A86:55D4 SER=5A37020565 LOCATION=1-5.2",
                vid=0x1A86,
                pid=0x55D4,
                serial_number="5A37020565",
            ),
        ]
        with tempfile.TemporaryDirectory() as tmp:
            ini_file = Path(tmp) / "test.ini"
            ini_file.write_text(
                '[ports]\n'
                'last_chassis_port=COM9\n'
                'last_chassis_hwid="USB VID:PID=1A86:55D4 SER=5A37020565 LOCATION=1-5.2"\n'
                'last_pen_port=COM5\n'
                'last_pen_hwid="USB VID:PID=1A86:55D5 SER=0123456789 LOCATION=1-5.3:x.2"\n',
                encoding="utf-8",
            )
            res = auto_resolve_hardware_ports(
                ini_path=ini_file,
                ports_provider=lambda: mock_ports,
            )
            self.assertEqual(res["chassis_port"], "COM9")
            self.assertEqual(res["pen_port"], "COM5")
            self.assertTrue(res["chassis_auto"])
            self.assertTrue(res["pen_auto"])

            manual = auto_resolve_hardware_ports(
                chassis_port="COM12",
                pen_port="COM15",
                ini_path=ini_file,
                ports_provider=lambda: mock_ports,
            )
            self.assertEqual(manual["chassis_port"], "COM12")
            self.assertEqual(manual["pen_port"], "COM15")
            self.assertFalse(manual["chassis_auto"])
            self.assertFalse(manual["pen_auto"])

            with self.assertRaisesRegex(ValueError, "--mock"):
                auto_resolve_hardware_ports(
                    ini_path=ini_file,
                    ports_provider=lambda: mock_ports[:2],  # Bluetooth only -> score < 0
                )

    def test_resolve_interactive_limit_mode_fail_closed_and_prompt(self) -> None:
        class _DummyPen:
            def __init__(self, pos_mm: float, di_ok: bool) -> None:
                self._pos = pos_mm
                self._di = di_ok

            def get_position_mm(self) -> float:
                return self._pos

            def read_upper_limit_switch(self) -> bool:
                return self._di

        # Explicit mode always preserved
        self.assertEqual(
            resolve_interactive_limit_mode("modbus_di", _DummyPen(0.0, False)),
            "modbus_di",
        )
        # DI active -> stays full hardware+encoder interlock
        self.assertEqual(
            resolve_interactive_limit_mode("auto", _DummyPen(0.0, True), is_tty=True),
            "encoder_and_di",
        )
        # DI inactive + top zero + interactive 'y' -> switches with confirmation
        self.assertEqual(
            resolve_interactive_limit_mode(
                "auto", _DummyPen(0.0, False), is_tty=True, input_fn=lambda _p: "y"
            ),
            "encoder_zero_only",
        )
        # DI inactive + top zero + interactive abort -> SafetyInterlockError
        with self.assertRaises(SafetyInterlockError):
            resolve_interactive_limit_mode(
                "auto", _DummyPen(0.0, False), is_tty=True, input_fn=lambda _p: ""
            )
        with self.assertRaises(SafetyInterlockError):
            resolve_interactive_limit_mode(
                "auto", _DummyPen(0.0, False), is_tty=True, input_fn=lambda _p: "n"
            )
        # Non-interactive or off-top -> fail-closed 'encoder_and_di'
        self.assertEqual(
            resolve_interactive_limit_mode("auto", _DummyPen(0.0, False), is_tty=False),
            "encoder_and_di",
        )
        self.assertEqual(
            resolve_interactive_limit_mode("auto", _DummyPen(12.0, False), is_tty=True),
            "encoder_and_di",
        )

    def test_rs485_adapter_defaults_parity_sync_and_return_to_top(self) -> None:
        ad = RS485ZAxisAdapter("COM5")
        self.assertEqual(ad.upper_limit_register, 0x0009)

        seen_parities: list[str] = []
        sync_calls = {"count": 0}
        return_delta = {"val": 0}

        class _FakeSerial:
            def __init__(self, parity: str) -> None:
                self.parity = parity

            def reset_input_buffer(self) -> None:
                return None

            def reset_output_buffer(self) -> None:
                return None

        class _FakeBus:
            @staticmethod
            def open_port(_port: str, baudrate: int = 19200, parity: str = serial.PARITY_EVEN):
                return _FakeSerial(parity), threading.RLock()

            @staticmethod
            def close_port(_port: str) -> None:
                return None

        class _FakeComm:
            def __init__(self, ser_obj: Any, slave_address: int = 1, bus_lock: Any = None) -> None:
                self.ser = ser_obj

            def test_connection(self) -> int:
                seen_parities.append(self.ser.parity)
                return 1

        class _FakeCtrl:
            def __init__(self, _comm: Any) -> None:
                pass

            def sync_from_hardware(self) -> dict[str, int]:
                sync_calls["count"] += 1
                return {"subdivision": 5000}

            def return_to_encoder_zero(self, _speed_mm_s: float) -> int:
                return return_delta["val"]

            def stop_motor(self, _mode: int = 0) -> None:
                return None

        ad._bus = _FakeBus
        ad._comm_cls = _FakeComm
        ad._ctrl_cls = _FakeCtrl
        banner = ad.open()
        self.assertIn("COM5", banner)
        self.assertEqual(seen_parities, [serial.PARITY_EVEN])
        self.assertEqual(sync_calls["count"], 1)

        return_delta["val"] = 0
        self.assertEqual(ad.return_to_top(2.0), 0)
        self.assertFalse(ad.z_moving)

        return_delta["val"] = -25000
        self.assertEqual(ad.return_to_top(2.0), -25000)
        self.assertTrue(ad.z_moving)

    def test_realsense_camera_retries_0x8007001f_and_falls_back_profile(self) -> None:
        calls: list[tuple[int, int, int]] = []
        mode = {"behavior": "transient_0x8007001f", "attempt": 0}

        class _FakeCfg:
            def __init__(self) -> None:
                self.streams: list[tuple[str, int, int, int]] = []

            def enable_device(self, _serial: str) -> None:
                return None

            def enable_stream(self, st: str, w: int, h: int, _fmt: str, f: int) -> None:
                self.streams.append((st, w, h, f))

        class _FakeProfile:
            def __init__(self, w: int, h: int) -> None:
                self._w = w
                self._h = h

            def get_device(self):
                return SimpleNamespace(first_depth_sensor=lambda: SimpleNamespace(get_depth_scale=lambda: 0.001))

            def get_stream(self, _st):
                intr = SimpleNamespace(
                    width=self._w,
                    height=self._h,
                    fx=900.0,
                    fy=900.0,
                    ppx=self._w / 2.0,
                    ppy=self._h / 2.0,
                    model="BrownConrady",
                    coeffs=[0.0, 0.0, 0.0, 0.0, 0.0],
                )
                return SimpleNamespace(as_video_stream_profile=lambda: SimpleNamespace(get_intrinsics=lambda: intr))

        class _FakePipe:
            def __init__(self) -> None:
                self.stopped = False

            def start(self, cfg: _FakeCfg):
                _, w, h, f = cfg.streams[0]
                calls.append((w, h, f))
                mode["attempt"] += 1
                if mode["behavior"] == "transient_0x8007001f" and mode["attempt"] == 1:
                    raise RuntimeError('hr returned: HResult 0x8007001f: "连到系统上的设备没有发挥作用。"')
                if mode["behavior"] == "profile_fallback" and (w, h, f) == (1280, 720, 30):
                    raise RuntimeError("Couldn't resolve requests")
                return _FakeProfile(w, h)

            def wait_for_frames(self, timeout_ms: int = 5000):
                return SimpleNamespace()

            def stop(self) -> None:
                self.stopped = True

        fake_rs = SimpleNamespace(
            stream=SimpleNamespace(color="color", depth="depth"),
            format=SimpleNamespace(bgr8="bgr8", z16="z16"),
            camera_info=SimpleNamespace(serial_number="serial"),
            config=_FakeCfg,
            pipeline=_FakePipe,
            align=lambda st: SimpleNamespace(st=st),
            context=lambda: SimpleNamespace(query_devices=lambda: []),
        )

        # Case 1: attempt 1 fails with HResult 0x8007001f, attempt 2 recovers cleanly
        cam1 = RealSenseRGBDCamera(
            warmup_frames=0, max_start_attempts=3, retry_delay_s=0.0, rs_module=fake_rs
        )
        self.assertEqual((cam1.width, cam1.height, cam1.fps), (1280, 720, 30))
        self.assertEqual(calls, [(1280, 720, 30), (1280, 720, 30)])
        cam1.close()

        # Case 2: 1280x720@30 not resolvable -> immediate profile fallback to 848x480@30
        calls.clear()
        mode["behavior"] = "profile_fallback"
        mode["attempt"] = 0
        cam2 = RealSenseRGBDCamera(
            warmup_frames=0, max_start_attempts=3, retry_delay_s=0.0, rs_module=fake_rs
        )
        self.assertEqual((cam2.width, cam2.height, cam2.fps), (848, 480, 30))
        self.assertEqual(calls, [(1280, 720, 30), (848, 480, 30)])
        cam2.close()

    def test_cli_control_scripts_removed(self) -> None:
        base = PROJECT_ROOT / "hand_eye_calibration"
        for removed_name in (
            "collect_charuco_samples.py",
            "solve_extrinsics_mount_a.py",
            "online_align_hover_test.py",
            "generate_charuco_board.py",
            "config.py",
        ):
            self.assertFalse((base / removed_name).exists(), f"CLI script still exists: {removed_name}")
        for mod in (calibration_workflow, visual_penetration_workflow):
            self.assertFalse(hasattr(mod, "main"))
            self.assertFalse(hasattr(mod, "_build_arg_parser"))

    def test_manual_measured_distances_forward_backward_zero_odom_and_json_roundtrip(self) -> None:
        true_R = make_mount_a_rotation_from_euler_deg(pitch_down_deg=41.5, yaw_deg=-1.8, roll_deg=1.2)
        true_t = np.array([-220.0, 14.0, 470.0], dtype=np.float64)
        true_T = make_se3(true_R, true_t)
        cfg = MountAChessboardCalibConfig(board_thickness_mm=3.0)

        # Case A: Hand-push forward/backward stops [260 -> 510 -> 370] with zero wheel odometry
        true_rev_seq = [260.0, 510.0, 370.0]
        raw_stations = []
        for idx, rev_mm in enumerate(true_rev_seq, start=1):
            cam = SyntheticChessboardCamera(
                T_C2V=true_T,
                pose_provider=lambda r=rev_mm: (-r, 0.0, 0.0),
                board_thickness_mm=3.0,
            )
            st = {
                "station_idx": idx,
                "reverse_odom_mm": 0.0,
                "measured_reverse_mm": None,
            }
            st.update(sample_chessboard_station_10frames(CameraAdapter(cam), cfg))
            raw_stations.append(st)

        with tempfile.TemporaryDirectory() as tmp:
            raw_json = Path(tmp) / "raw_stations.json"
            save_raw_stations_json(raw_stations, raw_json, cfg=cfg, s_ground_mm=124.5)
            loaded = load_raw_stations_json(raw_json)

        self.assertEqual(loaded["schema_version"], "gp290_raw_stations_v1")
        self.assertAlmostEqual(loaded["s_ground_mm"], 124.5, places=3)
        self.assertEqual(len(loaded["stations"]), 3)

        for st, meas_mm in zip(loaded["stations"], true_rev_seq):
            st["measured_reverse_mm"] = meas_mm

        res_a = solve_mount_a_chessboard_extrinsics(
            loaded["stations"], cfg, s_ground_mm=loaded["s_ground_mm"]
        )
        self.assertEqual(res_a["distance_source_mode"], "measured_per_station")
        self.assertEqual(res_a["odom_slip_scale_source"], "default_manual_no_odom")
        self.assertEqual(res_a["odom_slip_scale"], 1.0)
        self.assertAlmostEqual(res_a["optical_scale_vs_measured"], 1.0, delta=0.03)
        self.assertFalse(res_a["scale_consistency_warning"])
        self.assertAlmostEqual(res_a["so3_check"]["det"], 1.0, places=7)
        # Summary rows must be sorted ascending by effective_x_mm (260 -> 370 -> 510)
        self.assertEqual(
            [s["effective_x_mm"] for s in res_a["per_station_summary"]],
            [260.0, 370.0, 510.0],
        )

        T_est_a = np.asarray(res_a["T_C2V"], dtype=np.float64)
        R_err_a = T_est_a[:3, :3] @ true_R.T
        rot_err_deg_a = float(
            np.degrees(np.arccos(max(-1.0, min(1.0, (np.trace(R_err_a) - 1.0) / 2.0))))
        )
        trans_err_mm_a = float(np.linalg.norm(T_est_a[:3, 3] - true_t))
        self.assertLess(rot_err_deg_a, 0.5)
        self.assertLess(trans_err_mm_a, 5.0)

        # Case B: Inaccurate wheel odom (true distance = 0.82 * wheel odom) does not degrade T_C2V
        inaccurate_scale = 0.82
        stations_b = []
        for st, meas_mm in zip(loaded["stations"], true_rev_seq):
            copy_st = dict(st)
            copy_st["reverse_odom_mm"] = meas_mm / inaccurate_scale
            copy_st["measured_reverse_mm"] = meas_mm
            stations_b.append(copy_st)

        res_b = solve_mount_a_chessboard_extrinsics(stations_b, cfg, s_ground_mm=124.5)
        self.assertEqual(res_b["distance_source_mode"], "measured_per_station")
        self.assertEqual(res_b["odom_slip_scale_source"], "odom_vs_optical_regression")
        self.assertAlmostEqual(res_b["odom_slip_scale"], inaccurate_scale, delta=0.03)
        T_est_b = np.asarray(res_b["T_C2V"], dtype=np.float64)
        self.assertLess(float(np.linalg.norm(T_est_b[:3, 3] - true_t)), 5.0)

        # Case C: Error guards for missing distance, tight span, and inverted distance signs
        partial = [dict(loaded["stations"][0]), dict(loaded["stations"][1])]
        partial[1]["measured_reverse_mm"] = None
        with self.assertRaisesRegex(ValueError, "Missing measured_reverse_mm"):
            solve_mount_a_chessboard_extrinsics(partial, cfg)

        tight = [dict(loaded["stations"][0]), dict(loaded["stations"][1])]
        tight[0]["measured_reverse_mm"] = 260.0
        tight[1]["measured_reverse_mm"] = 263.0
        with self.assertRaisesRegex(ValueError, "span is < 10.0 mm"):
            solve_mount_a_chessboard_extrinsics(tight, cfg)

        inverted = [dict(s) for s in loaded["stations"]]
        for st, meas_mm in zip(inverted, true_rev_seq):
            st["measured_reverse_mm"] = -meas_mm
        with self.assertRaisesRegex(ValueError, "Inverted station distance sign"):
            solve_mount_a_chessboard_extrinsics(inverted, cfg)

    def test_interlock_disabled_allows_free_motion_and_2mm_s_board_hover(self) -> None:
        cfg = MountAChessboardCalibConfig()
        self.assertEqual(cfg.board_hover_speed_mm_s, 2.0)
        self.assertEqual(cfg.board_retract_speed_mm_s, 2.0)

        chassis_be = MockChassisBridge()
        chassis_be.open()
        pen_be = MockZAxisAdapter(initial_z_mm=0.0)
        pen_be.open()
        step_hook = lambda dt: (chassis_be.step(dt), pen_be.step(dt))

        chassis_ad = ChassisAdapter(chassis_be, step_hook=step_hook)
        pen_ad = PenetrometerAdapter(pen_be, limit_mode="mock", step_hook=step_hook)
        guard = SafetyInterlockGuard(chassis_ad, pen_ad, interlock_enabled=False)
        g_chassis = GuardedChassisController(chassis_ad, guard)
        g_pen = GuardedPenController(pen_ad, guard)

        self.assertFalse(guard.interlock_enabled)

        # Lower Z to 50 mm -> vision stays unfrozen and chassis can move freely
        g_pen.move_to_position_mm(50.0, speed_mm_s=10.0)
        self.assertAlmostEqual(pen_be.z_mm, 50.0, delta=0.3)
        self.assertFalse(guard.vision_frozen)

        g_chassis.move_linear_distance_mm(-30.0, speed_mm_s=35.0)
        self.assertAlmostEqual(chassis_be.true_x_mm, -30.0, delta=2.0)

        # While chassis has non-zero velocity, Z descent still succeeds when interlock is disabled
        chassis_be.send_velocity(0.05, 0.0)
        z_after_jog = g_pen.jog_step_mm(5.0, speed_mm_s=2.0)
        self.assertAlmostEqual(z_after_jog, 55.0, delta=0.3)
        self.assertFalse(guard.vision_frozen)
        chassis_be.stop()

        g_pen.home_to_top(speed_mm_s=35.0)
        pen_be.motion_log.clear()

        # Run Function 2b board hover & retract at 2.0 mm/s over >120 mm (>60 s travel) without timeout
        wf = SemiAutoCalibrationWorkflow(
            chassis=g_chassis,
            pen=g_pen,
            camera=CameraAdapter(SyntheticChessboardCamera(T_C2V=make_gp290_default_extrinsics())),
            guard=guard,
            cfg=cfg,
            step_hook=step_hook,
        )
        hover_info = wf.run_board_alignment_hover(125.0, confirm_fn=lambda _p: "")
        self.assertAlmostEqual(hover_info["hover_actual_mm"], 123.5, delta=0.35)
        self.assertFalse(hover_info["vision_frozen_during_hover"])
        self.assertAlmostEqual(pen_be.z_mm, 0.0, delta=0.2)
        self.assertEqual([m["speed_mm_s"] for m in pen_be.motion_log[-2:]], [2.0, 2.0])
        self.assertEqual([m["cmd"] for m in pen_be.motion_log[-2:]], ["down", "return_to_top"])

        # Toggling interlock ON dynamically enforces checks; toggling OFF clears freeze & unlocks
        guard.set_interlock_enabled(True)
        g_pen.move_to_position_mm(5.0, speed_mm_s=2.0)
        self.assertTrue(guard.vision_frozen)
        with self.assertRaises(SafetyInterlockError):
            g_chassis.set_velocity_mm_s(30.0, 0.0)
        guard.set_interlock_enabled(False)
        self.assertFalse(guard.vision_frozen)
        g_chassis.set_velocity_mm_s(-20.0, 0.0)
        g_chassis.brake_and_lock(settle_s=0.05)

    def test_full_manual_calibration_with_step_distances_lateral_shift_and_custom_ref_corner(
        self,
    ) -> None:
        true_R = make_mount_a_rotation_from_euler_deg(pitch_down_deg=39.5, yaw_deg=1.4, roll_deg=-1.1)
        true_t = np.array([-235.0, -8.0, 465.0], dtype=np.float64)
        true_T = make_se3(true_R, true_t)
        cfg = MountAChessboardCalibConfig(
            square_size_mm=20.0,
            ref_corner_row=1,
            ref_corner_col=5,
            ref_offset_y_mm=15.0,
            board_thickness_mm=2.5,
        )
        self.assertEqual(cfg.expected_row0_mm, 200.0)
        self.assertEqual(cfg.expected_col0_mm, 140.0)

        # User captures 3 stops with manual step distances (+260, +250, -140) and lateral shifts
        step_deltas = [260.0, 250.0, -140.0]
        cum_dists = [260.0, 510.0, 370.0]
        lat_deltas = [0.0, -25.0, 20.0]

        stations = []
        for idx, (step_d, cum_d, lat_d) in enumerate(
            zip(step_deltas, cum_dists, lat_deltas), start=1
        ):
            y_v = cfg.ref_offset_y_mm + lat_d
            cam = SyntheticChessboardCamera(
                T_C2V=true_T,
                square_size_mm=cfg.square_size_mm,
                ref_row=cfg.ref_corner_row,
                ref_col=cfg.ref_corner_col,
                board_thickness_mm=cfg.board_thickness_mm,
                pose_provider=lambda r=cum_d, y=y_v: (-r, -y, 0.0),
            )
            st = {
                "station_idx": idx,
                "reverse_odom_mm": 0.0,
                "step_delta_mm": step_d,
                "measured_reverse_mm": cum_d,
                "measured_lateral_mm": lat_d,
            }
            st.update(sample_chessboard_station_10frames(CameraAdapter(cam), cfg))
            stations.append(st)

        with tempfile.TemporaryDirectory() as tmp:
            raw_json = Path(tmp) / "full_manual_stations.json"
            save_raw_stations_json(stations, raw_json, cfg=cfg, s_ground_mm=127.0)
            loaded = load_raw_stations_json(raw_json)

        self.assertEqual([s["step_delta_mm"] for s in loaded["stations"]], step_deltas)
        self.assertEqual([s["measured_lateral_mm"] for s in loaded["stations"]], lat_deltas)
        self.assertEqual(loaded["cfg"]["ref_corner_row"], 1)
        self.assertEqual(loaded["cfg"]["ref_corner_col"], 5)
        self.assertAlmostEqual(loaded["cfg"]["ref_offset_y_mm"], 15.0, places=3)

        res = solve_mount_a_chessboard_extrinsics(
            loaded["stations"], cfg, s_ground_mm=loaded["s_ground_mm"]
        )
        T_est = np.asarray(res["T_C2V"], dtype=np.float64)
        R_err = T_est[:3, :3] @ true_R.T
        rot_err_deg = float(
            np.degrees(np.arccos(max(-1.0, min(1.0, (np.trace(R_err) - 1.0) / 2.0))))
        )
        trans_err_mm = float(np.linalg.norm(T_est[:3, 3] - true_t))
        self.assertAlmostEqual(res["so3_check"]["det"], 1.0, places=7)
        self.assertLess(rot_err_deg, 0.5)
        self.assertLess(trans_err_mm, 5.0)
        self.assertAlmostEqual(res["optical_scale_vs_measured"], 1.0, delta=0.03)
        self.assertAlmostEqual(res["ref_offset_y_mm"], 15.0, places=3)
        self.assertLess(res["residual_rms_3d_mm"], 5.0)

    def test_chassis_bridge_continuous_velocity_renews_deadline_without_stutter(self) -> None:
        from chassis_control import ControlSession
        from chassis_diagnostic import encode_command

        bridge = ChassisBridge("COM_TEST")
        fake_t = [100.0]
        bridge.session = ControlSession(clock=lambda: fake_t[0])
        bridge.session.set_enabled(True)

        class _FakeLink:
            def __init__(self) -> None:
                self.frames: list[bytes] = []

            def write(self, data: bytes) -> int:
                self.frames.append(bytes(data))
                return len(data)

        link = _FakeLink()
        expected_cmd = encode_command(0.035, 0.0)
        stop_cmd = encode_command(0.0, 0.0)

        for _ in range(160):  # 8.0 s > 0.6 s and > 5.0 s renewal
            bridge.send_velocity(0.035, 0.0, duration=5.0)
            bridge.session.tick(link)
            fake_t[0] += 0.05

        self.assertGreaterEqual(len(link.frames), 150)
        self.assertTrue(all(f == expected_cmd for f in link.frames))
        self.assertNotIn(stop_cmd, link.frames)

        # Dead-man lease (0.20 s) must still expire when send_velocity pauses
        fake_t[0] += 0.25
        bridge.session.tick(link)
        self.assertEqual(bridge.session.target, (0.0, 0.0))
        self.assertEqual(link.frames[-1], stop_cmd)

    def test_chassis_distance_control_polarity_scale_and_wrong_dir_guard(self) -> None:
        class _CustomOdomChassisBridge(MockChassisBridge):
            def __init__(self, *, physical_cmd_sign: float = 1.0, odom_report_sign: float = 1.0, **kw):
                super().__init__(**kw)
                self.physical_cmd_sign = physical_cmd_sign
                self.odom_report_sign = odom_report_sign

            def step(self, dt_s: float) -> None:
                with self._lock:
                    dt = max(0.0, float(dt_s))
                    v_true = self.cmd_vx * self.physical_cmd_sign * 1000.0 * self.true_odom_scale
                    self.true_x_mm += v_true * dt
                    v_odom = self.cmd_vx * self.odom_report_sign * 1000.0 * self.reported_odom_scale
                    self.odom_x_mm += v_odom * dt

        # Case A: Reversed rover wiring (physical_cmd_sign = -1, odom_report_sign = +1 -> raw_x & phys_x both opposite?
        #Wait: if hardware +Vx drives backward, encoder +vx also reports opposite of +X_V!)
        # Actually simulate both: Case 1 = chassis reversed relative to {V} (phys=-1, odom=-1 relative to +cmd -> encoder sees cmd*1000*scale in its own X, which is -X_V!)
        be1 = MockChassisBridge(initial_x_mm=0.0, true_odom_scale=0.95, reported_odom_scale=1.0)
        be1.open()
        ad1 = ChassisAdapter(
            be1,
            step_hook=be1.step,
            cmd_vx_sign=-1.0,
            odom_vx_sign=-1.0,
            distance_scale=0.95,
        )
        res1 = ad1.move_linear_distance_mm(120.0, speed_mm_s=35.0, pos_tol_mm=1.5)
        self.assertAlmostEqual(be1.true_x_mm, -120.0, delta=2.0)  # +120 mm along reversed rover
        self.assertAlmostEqual(res1["actual_odom_mm"], 120.0, delta=2.0)
        self.assertTrue(all(vx <= 0.0 for vx, _ in be1.command_history[:-1]))

        # Case B: Forward command drives forward (+1), but telemetry odom is negated (-1):
        # misconfigured (+1, +1) MUST trip wrong-direction guard cleanly instead of running away!
        be2 = _CustomOdomChassisBridge(physical_cmd_sign=1.0, odom_report_sign=-1.0)
        be2.open()
        ad2 = ChassisAdapter(be2, step_hook=be2.step, cmd_vx_sign=1.0, odom_vx_sign=1.0)
        with self.assertRaisesRegex(RuntimeError, "底盘里程方向异常"):
            ad2.move_linear_distance_mm(100.0, speed_mm_s=35.0)
        self.assertLess(abs(be2.true_x_mm), 20.0)

        # Configuring odom_vx_sign=-1 fixes it cleanly
        be2.true_x_mm = 0.0
        be2.zero_odom()
        ad2.configure_linear_calibration(cmd_vx_sign=1.0, odom_vx_sign=-1.0, distance_scale=1.0)
        res2 = ad2.move_linear_distance_mm(100.0, speed_mm_s=35.0, pos_tol_mm=1.5)
        self.assertAlmostEqual(be2.true_x_mm, 100.0, delta=2.0)
        self.assertAlmostEqual(res2["actual_odom_mm"], 100.0, delta=2.0)

    def test_manual_calib_midway_odom_reset_does_not_corrupt_slip_scale(self) -> None:
        true_R = make_mount_a_rotation_from_euler_deg(pitch_down_deg=41.0, yaw_deg=-2.0, roll_deg=1.0)
        true_t = np.array([-240.0, 10.0, 450.0], dtype=np.float64)
        true_T = make_se3(true_R, true_t)
        cfg = MountAChessboardCalibConfig()

        # Reproduce user's real screenshot pattern: stationary/zeroed odom between stops 1 and 2
        meas_seq = [250.0, 350.0, 450.0, 550.0]
        fake_rev_odoms_reset = [-88.59, 0.0, -92.51, -187.44]
        stations_reset = []
        for idx, (meas_mm, r_o) in enumerate(zip(meas_seq, fake_rev_odoms_reset), start=1):
            cam = SyntheticChessboardCamera(
                T_C2V=true_T, pose_provider=lambda r=meas_mm: (-r, 0.0, 0.0)
            )
            st = {
                "station_idx": idx,
                "reverse_odom_mm": r_o,
                "measured_reverse_mm": meas_mm,
            }
            st.update(sample_chessboard_station_10frames(CameraAdapter(cam), cfg))
            stations_reset.append(st)

        res_reset = solve_mount_a_chessboard_extrinsics(stations_reset, cfg, s_ground_mm=120.0)
        self.assertEqual(res_reset["odom_slip_scale_source"], "default_manual_odom_inconsistent")
        self.assertEqual(res_reset["odom_slip_scale"], 1.0)
        self.assertFalse(res_reset["odom_polarity_inverted"])

        # Consistent monotonic inverted odom across stops (no mid-way reset): [-50, -146, -242, -338] -> ~1.0417x + inverted flag
        stations_inv = []
        for st, r_o in zip(stations_reset, (-50.0, -146.0, -242.0, -338.0)):
            c = dict(st)
            c["reverse_odom_mm"] = r_o
            stations_inv.append(c)
        res_inv = solve_mount_a_chessboard_extrinsics(stations_inv, cfg, s_ground_mm=120.0)
        self.assertEqual(res_inv["odom_slip_scale_source"], "odom_vs_optical_inverted_sign")
        self.assertTrue(res_inv["odom_polarity_inverted"])
        self.assertAlmostEqual(res_inv["odom_slip_scale"], 100.0 / 96.0, delta=0.05)

    def test_longitudinal_board_target_positioning_distance_and_visual_x_modes(self) -> None:
        true_R = make_mount_a_rotation_from_euler_deg(pitch_down_deg=45.0, yaw_deg=0.0, roll_deg=0.0)
        true_t = np.array([-160.0, 8.0, 460.0], dtype=np.float64)
        true_T = make_se3(true_R, true_t)
        board_thick = 3.0
        calib = {
            "T_C2V": true_T.tolist(),
            "s_ground_mm": 120.0,
            "board_thickness_mm": board_thick,
            "odom_slip_scale": 1.0,
        }

        # 1. Arbitrary corner pixel resolution on board plane Z_V = board_thickness_mm
        chassis_1 = MockChassisBridge(initial_x_mm=-240.0, initial_y_mm=22.0, initial_yaw_rad=0.0)
        chassis_1.open()
        pen_1 = MockZAxisAdapter(initial_z_mm=0.0)
        pen_1.open()
        cam_1 = SyntheticChessboardCamera(
            T_C2V=true_T, board_thickness_mm=board_thick, pose_provider=chassis_1.get_true_pose
        )
        hook_1 = lambda dt: (chassis_1.step(dt), pen_1.step(dt))
        c_ad_1 = ChassisAdapter(chassis_1, step_hook=hook_1)
        p_ad_1 = PenetrometerAdapter(pen_1, limit_mode="mock", step_hook=hook_1)
        guard_1 = SafetyInterlockGuard(c_ad_1, p_ad_1, interlock_enabled=False)
        cam_ad_1 = CameraAdapter(cam_1)

        rgbd0 = cam_ad_1.get_aligned_rgbd()
        det = detect_and_reorder_chessboard_11x8(rgbd0.color_bgr, cols=11, rows=8)
        self.assertIsNotNone(det)
        grid0, _ = det
        # Pick (row=3, col=4) -> physically located at X_O = +60.0 mm relative to C7!
        u34, v34 = float(grid0[3, 4, 0]), float(grid0[3, 4, 1])
        t_est = compute_board_target_in_vehicle(u34, v34, rgbd0, calib, use_board_plane=True)
        self.assertTrue(t_est["valid"])
        self.assertAlmostEqual(t_est["dx_mm"], 300.0, delta=2.0)

        wf_dist = LongitudinalTargetPositioningWorkflow(
            calib_data=calib,
            chassis=GuardedChassisController(c_ad_1, guard_1),
            camera=cam_ad_1,
            guard=guard_1,
            cfg=LongitudinalPositioningConfig(execution_mode="distance_only", speed_mm_s=30.0),
            step_hook=hook_1,
        )
        res_dist = wf_dist.run(target_dx_mm=t_est["dx_mm"], target_corner_rc=(3, 4))
        self.assertEqual(res_dist["execution_mode"], "distance_only")
        self.assertAlmostEqual(chassis_1.true_x_mm, 60.0, delta=2.5)
        self.assertAlmostEqual(chassis_1.true_y_mm, 22.0, delta=0.1)  # No lateral steering
        self.assertTrue(all(abs(wz) < 1e-9 for _, wz in chassis_1.command_history))
        self.assertFalse(res_dist["z_axis_moved"])
        self.assertEqual(len(pen_1.motion_log), 0)

        # 2. visual_x_closed_loop + blind-zone odom handoff (strictly X-only, Z untouched)
        chassis_2 = MockChassisBridge(initial_x_mm=-220.0, initial_y_mm=30.0, initial_yaw_rad=0.0)
        chassis_2.open()
        pen_2 = MockZAxisAdapter(initial_z_mm=0.0)
        pen_2.open()
        cam_2 = SyntheticChessboardCamera(
            T_C2V=true_T, board_thickness_mm=board_thick, pose_provider=chassis_2.get_true_pose
        )

        def _hook_2(dt: float) -> None:
            chassis_2.step(dt)
            pen_2.step(dt)
            if chassis_2.true_x_mm > -40.0:  # blind zone near corner (row=2, col=2) -> X_O = +40 mm
                cam_2.corrupt_view = True

        c_ad_2 = ChassisAdapter(chassis_2, step_hook=_hook_2)
        p_ad_2 = PenetrometerAdapter(pen_2, limit_mode="mock", step_hook=_hook_2)
        wf_vis = LongitudinalTargetPositioningWorkflow(
            calib_data=calib,
            chassis=c_ad_2,
            camera=CameraAdapter(cam_2),
            guard=None,  # works without Z-axis guard too
            cfg=LongitudinalPositioningConfig(execution_mode="visual_x_closed_loop", speed_mm_s=25.0),
            step_hook=_hook_2,
        )
        res_vis = wf_vis.run(target_corner_rc=(2, 2))
        self.assertEqual(res_vis["execution_mode"], "visual_x_closed_loop")
        self.assertTrue(res_vis["blind_zone_completed"])
        self.assertAlmostEqual(chassis_2.true_x_mm, 40.0, delta=3.0)
        self.assertAlmostEqual(chassis_2.true_y_mm, 30.0, delta=0.1)
        self.assertTrue(all(abs(wz) < 1e-9 for _, wz in chassis_2.command_history))
        self.assertEqual(len(pen_2.motion_log), 0)

        # 3. Wrong-direction visual guard triggers immediate auto-stop if cmd_vx_sign is wrong
        chassis_3 = MockChassisBridge(initial_x_mm=-220.0)
        chassis_3.open()
        cam_3 = SyntheticChessboardCamera(
            T_C2V=true_T, board_thickness_mm=board_thick, pose_provider=chassis_3.get_true_pose
        )
        c_ad_3 = ChassisAdapter(chassis_3, step_hook=chassis_3.step, cmd_vx_sign=-1.0, odom_vx_sign=-1.0)
        wf_bad = LongitudinalTargetPositioningWorkflow(
            calib_data=calib,
            chassis=c_ad_3,
            camera=CameraAdapter(cam_3),
            cfg=LongitudinalPositioningConfig(
                execution_mode="visual_x_closed_loop", speed_mm_s=25.0, wrong_dir_guard_mm=10.0
            ),
            step_hook=chassis_3.step,
        )
        with self.assertRaisesRegex(RuntimeError, "自动刹停"):
            wf_bad.run(target_corner_rc=(0, 7))
        self.assertGreater(abs(chassis_3.true_x_mm - (-220.0)), 8.0)
        self.assertLess(abs(chassis_3.true_x_mm - (-220.0)), 25.0)
        self.assertEqual(chassis_3.cmd_vx, 0.0)

    def test_chassis_slow_speed_long_distance_no_spurious_timeout(self) -> None:
        # 120 mm @ 1.0 mm/s = 120 s simulated (> old 75 s timeout computed with floor 5.0 mm/s)
        be = MockChassisBridge(initial_x_mm=0.0)
        be.open()
        ad = ChassisAdapter(be, step_hook=be.step)
        res = ad.move_linear_distance_mm(120.0, speed_mm_s=1.0, pos_tol_mm=1.5, settle_s=0.05)
        self.assertAlmostEqual(be.true_x_mm, 120.0, delta=2.0)
        self.assertAlmostEqual(res["actual_odom_mm"], 120.0, delta=2.0)
        self.assertTrue(all(abs(vx) <= 0.001 + 1e-9 for vx, _ in be.command_history))
        self.assertTrue(all(abs(wz) < 1e-9 for _, wz in be.command_history))

    def test_chassis_bridge_sdo_velocity_eliminates_low_speed_truncation(self) -> None:
        """Verify 0.1 rpm 4-wheel SDO VELOCITY removes 5 mm/s legacy short truncation & safely falls back."""

        def _make_legacy_frame(vx_mm_s: int, wz_mrad_s: int = 0) -> bytes:
            frame = bytearray(24)
            frame[0] = 0x7B
            frame[1] = 0
            struct.pack_into(">10h", frame, 2, int(vx_mm_s), 0, int(wz_mrad_s), 0, 0, 0, 0, 0, 0, 24000)
            csum = 0
            for b in frame[:22]:
                csum ^= b
            frame[22] = csum
            frame[23] = 0x7D
            return bytes(frame)

        def _make_e2_frame(
            vel_raw_by_motor: dict[str, int],
            *,
            seq: int = 1,
            tick_ms: int = 100,
            fresh_mask_by_motor: dict[str, int] | None = None,
            valid_mask_by_motor: dict[str, int] | None = None,
        ) -> bytes:
            frame = bytearray(250)
            frame[:5] = b"\x7e\xe2\x01\xfa\x00"
            struct.pack_into("<II", frame, 5, seq, tick_ms)
            frame[13:15] = bytes((12, 4))
            widths = sum((SDO_OBJECTS[i]["width"] - 1) << (i * 2) for i in range(12))
            nodes = (("A", 1), ("B", 3), ("C", 2), ("D", 4))
            vel_idx = next(i for i, obj in enumerate(SDO_OBJECTS[:12]) if obj["name"] == "VELOCITY")
            for target, (name, node_id) in enumerate(nodes):
                offset = 15 + 58 * target
                v_mask = 0xFFF if valid_mask_by_motor is None else int(valid_mask_by_motor.get(name, 0xFFF))
                f_mask = v_mask if fresh_mask_by_motor is None else int(fresh_mask_by_motor.get(name, v_mask))
                struct.pack_into("<BHHH", frame, offset, node_id, v_mask, f_mask, 0)
                frame[offset + 7 : offset + 10] = widths.to_bytes(3, "little")
                raw_vel = int(vel_raw_by_motor.get(name, 0))
                struct.pack_into("<I", frame, offset + 10 + vel_idx * 4, raw_vel & 0xFFFFFFFF)
            struct.pack_into("<H", frame, len(frame) - 3, crc16_ccitt(frame[:-3]))
            frame[-1] = 0x7F
            return bytes(frame)

        v_expected_5rpm = math.pi * 0.15 * 5.0 / (8.0 * 60.0)  # 0.0049087385 m/s
        vel_5rpm_raw = {"A": 50, "B": 50, "C": -50, "D": -50}

        # 1. 20.0 s at 5 rpm (legacy short truncates 4.9087 mm/s -> 4 mm/s)
        fake_t = [100.0]
        with patch.object(hw_if.time, "monotonic", side_effect=lambda: fake_t[0]):
            bridge = ChassisBridge("COM_TEST")
            bridge.session.clock = lambda: fake_t[0]
            # Seed initial t0 packet at zero speed
            bridge.session.receive(_make_legacy_frame(0) + _make_e2_frame({"A": 0, "B": 0, "C": 0, "D": 0}, seq=1))
            bridge._update_odometry_from_session()
            for step in range(1, 201):
                fake_t[0] += 0.1
                pkt = _make_legacy_frame(4) + _make_e2_frame(vel_5rpm_raw, seq=step + 1, tick_ms=step * 100)
                bridge.session.receive(pkt)
                bridge._update_odometry_from_session()
            pose = bridge.get_odom_pose()
            self.assertTrue(pose.valid)
            self.assertEqual(pose.odom_source, "sdo_velocity")
            self.assertAlmostEqual(pose.vx_m_s, v_expected_5rpm, delta=1e-6)
            self.assertAlmostEqual(pose.x_mm, v_expected_5rpm * 1000.0 * 20.0, delta=0.5)

            # 1b. Fragmented serial delivery (legacy arrives before trailing E2) must NOT double-count dt
            fake_t[0] = 200.0
            bridge_frag = ChassisBridge("COM_TEST")
            bridge_frag.session.clock = lambda: fake_t[0]
            bridge_frag.session.receive(_make_legacy_frame(4) + _make_e2_frame(vel_5rpm_raw, seq=1))
            bridge_frag._update_odometry_from_session()
            for step in range(1, 51):
                fake_t[0] += 0.08
                bridge_frag.session.receive(_make_legacy_frame(4))
                bridge_frag._update_odometry_from_session()
                fake_t[0] += 0.02
                bridge_frag.session.receive(_make_e2_frame(vel_5rpm_raw, seq=step + 1, tick_ms=step * 100))
                bridge_frag._update_odometry_from_session()
            pose_frag = bridge_frag.get_odom_pose()
            self.assertEqual(pose_frag.odom_source, "sdo_velocity")
            self.assertAlmostEqual(pose_frag.x_mm, v_expected_5rpm * 1000.0 * 5.0, delta=0.1)

        # 2. End-to-end ChassisAdapter.move_linear_distance_mm(100.0, speed_mm_s=5.0)
        def _run_physical_5mm_move(*, use_sdo: bool) -> tuple[float, dict]:
            t_sim = [500.0]
            true_x_mm = [0.0]
            last_tx_t = [500.0]
            seq_cnt = [1]
            with patch.object(hw_if.time, "monotonic", side_effect=lambda: t_sim[0]):
                be = ChassisBridge("COM_TEST", use_sdo_velocity=use_sdo)
                be.session.clock = lambda: t_sim[0]
                be.session.enabled = True
                be.session.receive(_make_legacy_frame(0) + _make_e2_frame({"A": 0, "B": 0, "C": 0, "D": 0}, seq=1))
                be._update_odometry_from_session()

                def _step(dt_s: float) -> None:
                    t_sim[0] += dt_s
                    cmd_vx, _ = be.session.target
                    # STM32 Convert: 5 mm/s -> 5 rpm -> true speed 4.9087 mm/s; legacy X_speed truncates to 4 mm/s
                    if abs(cmd_vx) > 1e-6:
                        rpm_quant = round((cmd_vx * 1000.0) * (8.0 * 60.0) / (math.pi * 150.0))
                        v_true_mm_s = rpm_quant * (math.pi * 150.0) / (8.0 * 60.0)
                        true_x_mm[0] += v_true_mm_s * dt_s
                        leg_vx = int(v_true_mm_s)  # C float -> short truncation toward zero
                        vel_raw = int(round(rpm_quant * 10.0))
                    else:
                        leg_vx = 0
                        vel_raw = 0
                    if (t_sim[0] - last_tx_t[0]) >= 0.0999:
                        last_tx_t[0] = t_sim[0]
                        seq_cnt[0] += 1
                        sdo_map = {"A": vel_raw, "B": vel_raw, "C": -vel_raw, "D": -vel_raw}
                        be.session.receive(
                            _make_legacy_frame(leg_vx)
                            + _make_e2_frame(sdo_map, seq=seq_cnt[0], tick_ms=int((t_sim[0] - 500.0) * 1000))
                        )
                        be._update_odometry_from_session()

                ad = ChassisAdapter(be, step_hook=_step)
                res = ad.move_linear_distance_mm(100.0, speed_mm_s=5.0, pos_tol_mm=1.5, settle_s=0.3)
                return true_x_mm[0], res

        true_legacy, res_legacy = _run_physical_5mm_move(use_sdo=False)
        self.assertGreater(true_legacy, 118.0)  # Reproduces +20 mm overshoot under truncated legacy odom
        self.assertEqual(res_legacy["odom_source"], "legacy_vx_mm_s")

        true_sdo, res_sdo = _run_physical_5mm_move(use_sdo=True)
        self.assertAlmostEqual(true_sdo, 99.0, delta=1.5)  # Overshoot completely eliminated
        self.assertEqual(res_sdo["odom_source"], "sdo_velocity")
        self.assertAlmostEqual(res_sdo["actual_odom_mm"], 99.0, delta=1.5)

        # 3. Ultra-low speed 1 mm/s (1.0 rpm, legacy X_speed truncated to 0)
        fake_t = [300.0]
        with patch.object(hw_if.time, "monotonic", side_effect=lambda: fake_t[0]):
            be_1 = ChassisBridge("COM_TEST")
            be_1.session.clock = lambda: fake_t[0]
            be_1.session.receive(_make_legacy_frame(0) + _make_e2_frame({"A": 10, "B": 10, "C": -10, "D": -10}, seq=1))
            be_1._update_odometry_from_session()
            p1 = be_1.get_odom_pose()
            self.assertEqual(p1.odom_source, "sdo_velocity")
            self.assertAlmostEqual(p1.vx_m_s, math.pi * 0.15 * 1.0 / (8.0 * 60.0), delta=1e-6)

            # 4. Incomplete (only 3/4 fresh) & stale (>0.5 s) SDO fallback
            fake_t[0] += 0.1
            be_1.session.receive(_make_legacy_frame(4))  # legacy-only, fresh E2 still within 0.5 s
            be_1._update_odometry_from_session()
            fake_t[0] += 0.1
            be_1.session.receive(
                _make_legacy_frame(4)
                + _make_e2_frame(vel_5rpm_raw, seq=2, fresh_mask_by_motor={"A": 0xFFF, "B": 0xFFF, "C": 0xFFF, "D": 0xFFD})
            )
            be_1._update_odometry_from_session()
            p_inc = be_1.get_odom_pose()
            self.assertEqual(p_inc.odom_source, "legacy_vx_mm_s")
            self.assertAlmostEqual(p_inc.vx_m_s, 0.004, delta=1e-7)

            # Restore fresh SDO, then advance past MONITOR_STALE_SECONDS (0.5 s)
            fake_t[0] += 0.1
            be_1.session.receive(_make_legacy_frame(4) + _make_e2_frame(vel_5rpm_raw, seq=3))
            be_1._update_odometry_from_session()
            self.assertEqual(be_1.get_odom_pose().odom_source, "sdo_velocity")
            fake_t[0] += 0.7
            be_1.session.receive(_make_legacy_frame(4))
            be_1._update_odometry_from_session()
            p_stale = be_1.get_odom_pose()
            self.assertEqual(p_stale.odom_source, "legacy_vx_mm_s")
            self.assertAlmostEqual(p_stale.vx_m_s, 0.004, delta=1e-7)

            # 5. Opposite-sign safety guard fallback
            fake_t[0] += 0.1
            be_1.session.receive(
                _make_legacy_frame(20)
                + _make_e2_frame({"A": -200, "B": -200, "C": 200, "D": 200}, seq=4)
            )
            be_1._update_odometry_from_session()
            p_opp = be_1.get_odom_pose()
            self.assertEqual(p_opp.odom_source, "legacy_vx_mm_s")
            self.assertAlmostEqual(p_opp.vx_m_s, 0.020, delta=1e-7)

            # 6. Reverse -5 mm/s (A/B = -50, C/D = +50, legacy X_speed = -4)
            fake_t[0] += 0.1
            be_1.session.receive(
                _make_legacy_frame(-4)
                + _make_e2_frame({"A": -50, "B": -50, "C": 50, "D": 50}, seq=5)
            )
            be_1._update_odometry_from_session()
            p_rev = be_1.get_odom_pose()
            self.assertEqual(p_rev.odom_source, "sdo_velocity")
            self.assertAlmostEqual(p_rev.vx_m_s, -v_expected_5rpm, delta=1e-6)

    def test_four_step_board_detection_selection_xyz_conversion_and_longitudinal_move(self) -> None:
        true_R = make_mount_a_rotation_from_euler_deg(pitch_down_deg=44.0, yaw_deg=-1.0, roll_deg=1.0)
        true_t = np.array([-180.0, 10.0, 460.0], dtype=np.float64)
        true_T = make_se3(true_R, true_t)
        board_thick = 3.0
        calib = {
            "T_C2V": true_T.tolist(),
            "s_ground_mm": 120.0,
            "board_thickness_mm": board_thick,
            "odom_slip_scale": 1.0,
        }

        chassis = MockChassisBridge(initial_x_mm=-240.0, initial_y_mm=16.0, initial_yaw_rad=0.0)
        chassis.open()
        pen = MockZAxisAdapter(initial_z_mm=0.0)
        pen.open()
        cam = SyntheticChessboardCamera(
            T_C2V=true_T, board_thickness_mm=board_thick, pose_provider=chassis.get_true_pose
        )
        hook = lambda dt: (chassis.step(dt), pen.step(dt))
        c_ad = ChassisAdapter(chassis, step_hook=hook)
        p_ad = PenetrometerAdapter(pen, limit_mode="mock", step_hook=hook)
        guard = SafetyInterlockGuard(c_ad, p_ad, interlock_enabled=False)
        cam_ad = CameraAdapter(cam)

        # Step 1: Recognize board
        rgbd0 = cam_ad.get_aligned_rgbd()
        det = detect_calibration_board_in_frame(rgbd0, calib_data=calib)
        self.assertTrue(det["detected"])
        self.assertEqual(det["corner_count"], 88)
        self.assertEqual(len(det["board_bbox_px"]), 4)
        self.assertIsNotNone(det["center_depth_mm"])
        self.assertIsNotNone(det["board_x_range_v_mm"])

        cam.corrupt_view = True
        det_bad = detect_calibration_board_in_frame(cam_ad.get_aligned_rgbd(), calib_data=calib)
        self.assertFalse(det_bad["detected"])
        self.assertEqual(det_bad["corner_count"], 0)
        cam.corrupt_view = False

        # Step 2: Select target (corner / invalid / snapped pixel / interior pixel)
        sel_corner = select_board_target(det, kind="corner", row=2, col=5)
        self.assertTrue(sel_corner["valid"])
        self.assertTrue(sel_corner["on_board"])
        self.assertEqual(sel_corner["label"], "角点(r2,c5)")

        sel_oob = select_board_target(det, kind="corner", row=9, col=12)
        self.assertFalse(sel_oob["valid"])
        self.assertEqual(sel_oob["reason"], "corner_index_out_of_range")

        grid = det["grid"]
        u25, v25 = float(grid[2, 5, 0]), float(grid[2, 5, 1])
        sel_snap = select_board_target(
            det, kind="pixel", u=u25 + 3.0, v=v25 - 2.0, snap_corner=True, snap_radius_px=25.0
        )
        self.assertTrue(sel_snap["valid"])
        self.assertEqual(sel_snap["kind"], "corner")
        self.assertEqual((sel_snap["row"], sel_snap["col"]), (2, 5))
        self.assertIsNotNone(sel_snap["snapped_from_uv"])

        mid_u = float(0.5 * (grid[2, 5, 0] + grid[3, 6, 0]))
        mid_v = float(0.5 * (grid[2, 5, 1] + grid[3, 6, 1]))
        sel_px = select_board_target(det, kind="pixel", u=mid_u, v=mid_v, snap_corner=False)
        self.assertTrue(sel_px["valid"])
        self.assertEqual(sel_px["kind"], "pixel")
        self.assertTrue(sel_px["on_board"])

        # Step 3: Compute XYZ (ray_plane & rgbd_3d) -> longitudinal chassis displacement
        # Corner (r2, c5) lies at X_O = +40.0 mm; from -240.0 mm expect dx = +280.0 mm
        xyz_ray = compute_target_xyz_and_chassis_displacement(
            sel_corner["u"],
            sel_corner["v"],
            rgbd0,
            calib,
            xyz_source="ray_plane",
            chassis_speed_mm_s=30.0,
        )
        self.assertTrue(xyz_ray["valid"])
        p_v_check = transform_points(true_T, np.asarray(xyz_ray["camera_xyz_mm"], dtype=np.float64))
        self.assertTrue(np.allclose(p_v_check, xyz_ray["vehicle_xyz_mm"], atol=1e-4))
        self.assertAlmostEqual(xyz_ray["chassis_displacement_mm"], 280.0, delta=2.0)
        self.assertEqual(xyz_ray["direction_label"], "前进 (+X)")
        self.assertAlmostEqual(xyz_ray["probe_drop_ref_mm"], 117.0, delta=0.1)
        self.assertGreater(xyz_ray["estimated_time_s"], 5.0)

        xyz_rgbd = compute_target_xyz_and_chassis_displacement(
            sel_corner["u"],
            sel_corner["v"],
            rgbd0,
            calib,
            xyz_source="rgbd_3d",
            chassis_speed_mm_s=30.0,
        )
        self.assertTrue(xyz_rgbd["valid"])
        self.assertAlmostEqual(
            xyz_rgbd["chassis_displacement_mm"], xyz_ray["chassis_displacement_mm"], delta=5.0
        )

        rgbd_no_depth = rgbd0.__class__(
            color_bgr=rgbd0.color_bgr,
            depth_mm=np.zeros_like(rgbd0.depth_mm),
            fx=rgbd0.fx,
            fy=rgbd0.fy,
            cx=rgbd0.cx,
            cy=rgbd0.cy,
            width=rgbd0.width,
            height=rgbd0.height,
            coeffs=rgbd0.coeffs,
            timestamp_s=rgbd0.timestamp_s,
            frame_number=rgbd0.frame_number,
        )
        xyz_bad_d = compute_target_xyz_and_chassis_displacement(
            sel_corner["u"], sel_corner["v"], rgbd_no_depth, calib, xyz_source="rgbd_3d"
        )
        self.assertFalse(xyz_bad_d["valid"])
        self.assertEqual(xyz_bad_d["reason"], "depth_invalid_for_rgbd_3d")

        # Step 4: Execute chassis longitudinal move (X-only, Z untouched)
        wf = LongitudinalTargetPositioningWorkflow(
            calib_data=calib,
            chassis=GuardedChassisController(c_ad, guard),
            camera=cam_ad,
            guard=guard,
            cfg=LongitudinalPositioningConfig(execution_mode="distance_only", speed_mm_s=35.0),
            step_hook=hook,
        )
        progress_events: list[dict] = []
        res_move = wf.run(
            target_dx_mm=xyz_ray["chassis_displacement_mm"],
            target_corner_rc=(2, 5),
            on_progress=progress_events.append,
        )
        self.assertEqual(res_move["status"], "completed")
        self.assertEqual(res_move["odom_source"], "mock")
        self.assertGreater(res_move["elapsed_s"], 1.0)
        self.assertTrue(any(ev.get("stage") == "distance_moving" for ev in progress_events))
        self.assertAlmostEqual(chassis.true_x_mm, 40.0, delta=2.5)
        self.assertAlmostEqual(chassis.true_y_mm, 16.0, delta=0.1)
        self.assertTrue(all(abs(wz) < 1e-9 for _, wz in chassis.command_history))
        self.assertFalse(res_move["z_axis_moved"])
        self.assertEqual(len(pen.motion_log), 0)

    def test_partial_wheel_sdo_recovers_odometry_when_stm32_legacy_zeroes_on_stale_motor_d(self) -> None:
        """Reproduce live COM9 fault (Motor D fresh=False -> STM32 24B X_speed=0) & verify recovery."""

        def _make_legacy_frame(vx_mm_s: int, wz_mrad_s: int = 0) -> bytes:
            frame = bytearray(24)
            frame[0] = 0x7B
            frame[1] = 0
            struct.pack_into(">10h", frame, 2, int(vx_mm_s), 0, int(wz_mrad_s), 0, 0, 0, 0, 0, 0, 22000)
            csum = 0
            for b in frame[:22]:
                csum ^= b
            frame[22] = csum
            frame[23] = 0x7D
            return bytes(frame)

        def _make_e2_no_d(vel_raw_abc: tuple[int, int, int], *, seq: int, tick_ms: int) -> bytes:
            frame = bytearray(250)
            frame[:5] = b"\x7e\xe2\x01\xfa\x00"
            struct.pack_into("<II", frame, 5, seq, tick_ms)
            frame[13:15] = bytes((12, 4))
            widths = sum((SDO_OBJECTS[i]["width"] - 1) << (i * 2) for i in range(12))
            vel_idx = next(i for i, obj in enumerate(SDO_OBJECTS[:12]) if obj["name"] == "VELOCITY")
            entries = (
                ("A", 1, 0xFFF, vel_raw_abc[0]),
                ("B", 3, 0xFFF, vel_raw_abc[1]),
                ("C", 2, 0xFFF, vel_raw_abc[2]),
                ("D", 4, 0x000, 0),
            )
            for target, (_name, node_id, f_mask, raw_v) in enumerate(entries):
                offset = 15 + 58 * target
                struct.pack_into("<BHHH", frame, offset, node_id, 0xFFF, f_mask, 0)
                frame[offset + 7 : offset + 10] = widths.to_bytes(3, "little")
                struct.pack_into("<I", frame, offset + 10 + vel_idx * 4, int(raw_v) & 0xFFFFFFFF)
            struct.pack_into("<H", frame, len(frame) - 3, crc16_ccitt(frame[:-3]))
            frame[-1] = 0x7F
            return bytes(frame)

        for speed_mm_s in (20.0, 5.0):
            with self.subTest(speed_mm_s=speed_mm_s):
                t_sim = [1000.0]
                true_x_mm = [0.0]
                last_tx_t = [1000.0]
                seq_cnt = [1]
                progress_events: list[dict] = []
                with patch.object(hw_if.time, "monotonic", side_effect=lambda: t_sim[0]):
                    be = ChassisBridge("COM9", use_sdo_velocity=True)
                    be.session.clock = lambda: t_sim[0]
                    be.session.enabled = True
                    be.session.receive(_make_legacy_frame(0) + _make_e2_no_d((0, 0, 0), seq=1, tick_ms=0))
                    be._update_odometry_from_session()
                    self.assertEqual(be.get_odom_pose().stale_wheels, ("D",))
                    self.assertEqual(be.get_odom_pose().odom_source, "sdo_velocity_partial")

                    def _step(dt_s: float) -> None:
                        t_sim[0] += dt_s
                        cmd_vx, _ = be.session.target
                        if abs(cmd_vx) > 1e-6:
                            rpm_quant = round((cmd_vx * 1000.0) * (8.0 * 60.0) / (math.pi * 150.0))
                            v_true_mm_s = rpm_quant * (math.pi * 150.0) / (8.0 * 60.0)
                            true_x_mm[0] += v_true_mm_s * dt_s
                            vel_raw = int(round(rpm_quant * 10.0))
                        else:
                            vel_raw = 0
                        if (t_sim[0] - last_tx_t[0]) >= 0.0999:
                            last_tx_t[0] = t_sim[0]
                            seq_cnt[0] += 1
                            # STM32 outputs legacy X_speed=0 whenever fresh_mask != 0x0F!
                            be.session.receive(
                                _make_legacy_frame(0)
                                + _make_e2_no_d(
                                    (vel_raw, vel_raw, -vel_raw),
                                    seq=seq_cnt[0],
                                    tick_ms=int((t_sim[0] - 1000.0) * 1000),
                                )
                            )
                            be._update_odometry_from_session()

                    ad = ChassisAdapter(be, step_hook=_step)
                    res = ad.move_linear_distance_mm(
                        100.0,
                        speed_mm_s=speed_mm_s,
                        pos_tol_mm=1.5,
                        settle_s=0.3,
                        on_progress=progress_events.append,
                    )
                    self.assertEqual(res["odom_source"], "sdo_velocity_partial")
                    self.assertEqual(res["stale_wheels"], ["D"])
                    self.assertAlmostEqual(res["actual_odom_mm"], 100.0, delta=2.0)
                    self.assertAlmostEqual(true_x_mm[0], 100.0, delta=2.5)
                    self.assertTrue(any(ev.get("stale_wheels") == ["D"] for ev in progress_events))


if __name__ == "__main__":
    unittest.main()

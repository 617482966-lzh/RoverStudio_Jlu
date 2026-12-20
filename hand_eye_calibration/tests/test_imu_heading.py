# -*- coding: utf-8 -*-
"""Offline unit & integration tests for D455F IMU heading-hold (anti-drift) control."""

from __future__ import annotations

import math
from pathlib import Path
import sys
import tempfile
import threading
import time
import unittest

import numpy as np

PROJECT_ROOT = Path(__file__).resolve().parents[2]
for p in (str(PROJECT_ROOT), str(PROJECT_ROOT / "pen")):
    if p not in sys.path:
        sys.path.insert(0, p)

from hand_eye_calibration.adapters import (
    CameraAdapter,
    ChassisAdapter,
    GuardedChassisController,
    GuardedPenController,
    PenetrometerAdapter,
    SafetyInterlockGuard,
    SyntheticChessboardCamera,
    make_gp290_default_extrinsics,
)
from hand_eye_calibration.calibration_workflow import (
    MountAChessboardCalibConfig,
    SemiAutoCalibrationWorkflow,
    solve_mount_a_chessboard_extrinsics,
)
from hand_eye_calibration.geometry_utils import make_mount_a_rotation_from_euler_deg, make_se3
from hand_eye_calibration.hardware_interfaces import MockChassisBridge, MockZAxisAdapter
from hand_eye_calibration.imu_heading import (
    D455fImuHeadingAdapter,
    HeadingHoldController,
    ImuHeadingConfig,
    MockImuHeadingAdapter,
    compute_gravity_up_unit_vector,
    project_gyro_to_vehicle_yaw_rate,
)


class _FakeMotionBackend:
    """Thread-safe fake `RealSenseMotionBackend` feeding accel/gyro frames in batches."""

    def __init__(self, accel_vec: np.ndarray, bias_gyro: np.ndarray, r_v2c: np.ndarray) -> None:
        self.accel_vec = np.asarray(accel_vec, dtype=np.float64)
        self.bias_gyro = np.asarray(bias_gyro, dtype=np.float64)
        self.r_v2c = np.asarray(r_v2c, dtype=np.float64)
        self._lock = threading.Lock()
        self.wz_true = 0.0
        self.stalled = False
        self.closed = False

    def open(self, serial: str = "") -> str:
        return "Fake D455F Motion Module (200/200Hz)"

    def poll_samples(self, max_frames: int = 64) -> list[tuple[str, float, float, float]]:
        with self._lock:
            if self.stalled or self.closed:
                return []
            wz = float(self.wz_true)
        g_vec = self.r_v2c @ np.array([0.0, 0.0, wz], dtype=np.float64) + self.bias_gyro
        a = self.accel_vec
        return [
            ("accel", float(a[0]), float(a[1]), float(a[2])),
            ("gyro", float(g_vec[0]), float(g_vec[1]), float(g_vec[2])),
            ("gyro", float(g_vec[0]), float(g_vec[1]), float(g_vec[2])),
        ]

    def close(self) -> None:
        with self._lock:
            self.closed = True


class TestImuHeadingHold(unittest.TestCase):
    def test_oblique_40deg_gravity_projection_recovers_exact_vehicle_yaw_rate(self) -> None:
        R_C2V = make_mount_a_rotation_from_euler_deg(40.0, yaw_deg=3.0, roll_deg=-2.0)
        R_V2C = R_C2V.T

        # Stationary support-reaction gravity vector (+Z_V) expressed in {C}
        g_c_up = R_V2C @ np.array([0.0, 0.0, 9.81], dtype=np.float64)
        up_unit_c = compute_gravity_up_unit_vector(np.tile(g_c_up, (12, 1)))
        np.testing.assert_allclose(up_unit_c, R_V2C @ np.array([0.0, 0.0, 1.0]), atol=1e-6)

        # Simulated rover yaw rotation wz = +0.075 rad/s around +Z_V plus static gyro bias
        gyro_bias_c = np.array([0.012, -0.018, 0.009], dtype=np.float64)
        wz_true = 0.075
        gyro_c = R_V2C @ np.array([0.0, 0.0, wz_true], dtype=np.float64) + gyro_bias_c

        wz_recovered = project_gyro_to_vehicle_yaw_rate(gyro_c, gyro_bias_c, up_unit_c, yaw_sign=1.0)
        self.assertAlmostEqual(wz_recovered, wz_true, delta=1e-6)

        wz_flipped = project_gyro_to_vehicle_yaw_rate(gyro_c, gyro_bias_c, up_unit_c, yaw_sign=-1.0)
        self.assertAlmostEqual(wz_flipped, -wz_true, delta=1e-6)

    def test_d455f_imu_adapter_with_fake_motion_backend_calibration_and_integration(self) -> None:
        R_C2V = make_mount_a_rotation_from_euler_deg(40.0, yaw_deg=0.0, roll_deg=1.5)
        R_V2C = R_C2V.T
        accel_c = R_V2C @ np.array([0.0, 0.0, 9.81], dtype=np.float64)
        bias_c = np.array([0.015, -0.01, 0.008], dtype=np.float64)
        fake = _FakeMotionBackend(accel_c, bias_c, R_V2C)

        cfg = ImuHeadingConfig(bias_calib_s=0.12, stale_timeout_s=0.20)
        adapter = D455fImuHeadingAdapter(
            cfg=cfg, backend_factory=lambda: fake, poll_sleep_s=0.005
        )
        try:
            desc = adapter.open()
            self.assertIn("Fake D455F", desc)
            self.assertTrue(adapter.wait_until_calibrated(timeout_s=2.0))
            st0 = adapter.get_state()
            self.assertTrue(st0.valid)
            self.assertTrue(st0.calibrated)
            self.assertAlmostEqual(st0.pitch_deg, -40.0, delta=0.5)
            self.assertAlmostEqual(st0.yaw_deg, 0.0, delta=0.1)

            # Rotate rover left (+0.25 rad/s around +Z_V) for ~0.25 s (~3.6 deg)
            with fake._lock:
                fake.wz_true = 0.25
            time.sleep(0.25)
            with fake._lock:
                fake.wz_true = 0.0
            time.sleep(0.03)

            st1 = adapter.get_state()
            self.assertGreater(st1.yaw_deg, 2.0)
            self.assertLess(st1.yaw_deg, 6.0)

            adapter.zero_heading()
            self.assertAlmostEqual(adapter.get_state().yaw_deg, 0.0, delta=0.2)

            # Stall backend -> fresh and valid should become False once stale_timeout expires
            with fake._lock:
                fake.stalled = True
            time.sleep(0.28)
            st_stale = adapter.get_state()
            self.assertFalse(st_stale.fresh)
            self.assertFalse(st_stale.valid)
        finally:
            adapter.close()
            self.assertTrue(fake.closed)

    def _run_3stop_calib_with_drift(self, *, use_imu: bool) -> dict:
        R_true = make_mount_a_rotation_from_euler_deg(40.0, yaw_deg=0.0, roll_deg=0.0)
        T_true = make_se3(R_true, np.array([-240.0, 10.0, 450.0], dtype=np.float64))
        chassis_be = MockChassisBridge(
            true_odom_scale=0.96,
            reported_odom_scale=1.0,
            yaw_drift_bias_rad_s=0.012,  # ~0.69 deg/s unequal-track drift (~5-10 deg across 3 stops)
        )
        chassis_be.open()
        imu_cfg = ImuHeadingConfig(enabled=use_imu)
        imu_be = (
            MockImuHeadingAdapter(
                chassis_be.get_true_pose,
                wz_provider=chassis_be.get_true_wz,
                cfg=imu_cfg,
            )
            if use_imu
            else None
        )
        if imu_be is not None:
            imu_be.open()

        pen_be = MockZAxisAdapter(initial_z_mm=0.0)
        pen_be.open()
        cam_be = SyntheticChessboardCamera(
            board_thickness_mm=0.0,
            T_C2V=T_true,
            pose_provider=chassis_be.get_true_pose,
            depth_noise_std_mm=0.0,
        )
        step_hook = lambda dt: (chassis_be.step(dt), pen_be.step(dt))

        chassis_ad = ChassisAdapter(
            chassis_be, step_hook=step_hook, imu_heading=imu_be, imu_cfg=imu_cfg
        )
        pen_ad = PenetrometerAdapter(pen_be, limit_mode="mock", step_hook=step_hook)
        cam_ad = CameraAdapter(cam_be)
        guard = SafetyInterlockGuard(chassis_ad, pen_ad)
        cfg = MountAChessboardCalibConfig(
            station_steps_mm=(-250.0, -140.0, -140.0),
            reverse_speed_mm_s=35.0,
            settle_s=0.1,
            frames_per_station=2,
            min_frame_hits=2,
        )
        wf = SemiAutoCalibrationWorkflow(
            chassis=GuardedChassisController(chassis_ad, guard),
            pen=GuardedPenController(pen_ad, guard),
            camera=cam_ad,
            guard=guard,
            cfg=cfg,
            step_hook=step_hook,
        )
        stations = wf.run_auto_reverse_sampling(input_fn=lambda _p: "")
        res = solve_mount_a_chessboard_extrinsics(stations, cfg, s_ground_mm=120.0)
        res["_stations"] = stations
        res["_final_true_yaw_deg"] = math.degrees(chassis_be.true_yaw_rad)
        if imu_be is not None:
            imu_be.close()
        return res

    def test_imu_heading_hold_suppresses_crawler_yaw_drift_in_3stop_calibration(self) -> None:
        open_loop = self._run_3stop_calib_with_drift(use_imu=False)
        self.assertGreater(open_loop["max_yaw_drift_deg"], 2.0)
        self.assertTrue(open_loop["yaw_drift_warning"])
        self.assertFalse(open_loop["_stations"][0]["imu_heading_used"])

        closed_loop = self._run_3stop_calib_with_drift(use_imu=True)
        self.assertLess(closed_loop["max_yaw_drift_deg"], 0.6)
        self.assertFalse(closed_loop["yaw_drift_warning"])
        self.assertLess(abs(closed_loop["_final_true_yaw_deg"]), 0.6)
        self.assertLess(closed_loop["residual_rms_3d_mm"], 2.0)
        self.assertTrue(all(st["imu_heading_used"] for st in closed_loop["_stations"]))

    def test_imu_heading_hold_failsafe_on_stale_imu_and_runaway_error(self) -> None:
        # 1. Faulted IMU -> move_linear_distance_mm degrades cleanly to open-loop wz=0.0
        chassis_be = MockChassisBridge(yaw_drift_bias_rad_s=0.01)
        chassis_be.open()
        imu_cfg = ImuHeadingConfig(enabled=True)
        imu_be = MockImuHeadingAdapter(
            chassis_be.get_true_pose, wz_provider=chassis_be.get_true_wz, cfg=imu_cfg
        )
        imu_be.open()
        imu_be.set_valid(False)

        chassis_ad = ChassisAdapter(
            chassis_be, step_hook=chassis_be.step, imu_heading=imu_be, imu_cfg=imu_cfg
        )
        res = chassis_ad.move_linear_distance_mm(-80.0, speed_mm_s=35.0)
        self.assertFalse(res["imu_heading_used"])
        self.assertEqual(res["imu_fallback_reason"], "simulated_imu_fault")
        self.assertTrue(all(abs(wz) < 1e-9 for _vx, wz in chassis_be.command_history))

        # 2. Runaway yaw error > max_error_fallback_deg latches fallback wz=0.0
        imu_be.set_valid(True)
        ctrl = HeadingHoldController(ImuHeadingConfig(max_error_fallback_deg=12.0))
        ctrl.reset(target_yaw_rad=0.0)
        chassis_be.true_yaw_rad = math.radians(15.0)
        wz_cmd, diag = ctrl.compute_wz_rad_s(imu_be.get_state(), dt_s=0.05)
        self.assertEqual(wz_cmd, 0.0)
        self.assertFalse(diag["active"])
        self.assertIn("yaw_err_exceeded", diag["reason"])

    def test_imu_open_retries_transient_0x8007001f_and_forbidden_api_absence(self) -> None:
        R_C2V = make_mount_a_rotation_from_euler_deg(40.0)
        R_V2C = R_C2V.T
        accel_c = R_V2C @ np.array([0.0, 0.0, 9.81], dtype=np.float64)
        bias_c = np.zeros(3, dtype=np.float64)
        attempts = {"n": 0}

        class _FlakyMotionBackend(_FakeMotionBackend):
            def open(self, serial: str = "") -> str:
                attempts["n"] += 1
                if attempts["n"] == 1:
                    raise RuntimeError('hr returned: HResult 0x8007001f: "连到系统上的设备没有发挥作用。"')
                return super().open(serial)

        adapter = D455fImuHeadingAdapter(
            cfg=ImuHeadingConfig(bias_calib_s=0.05),
            backend_factory=lambda: _FlakyMotionBackend(accel_c, bias_c, R_V2C),
            poll_sleep_s=0.005,
            max_open_attempts=3,
            retry_delay_s=0.0,
        )
        try:
            desc = adapter.open()
            self.assertIn("Fake D455F", desc)
            self.assertEqual(attempts["n"], 2)
        finally:
            adapter.close()

        calib_src = (
            PROJECT_ROOT / "hand_eye_calibration" / "calibration_workflow.py"
        ).read_text(encoding="utf-8")
        self.assertNotIn("calibrateHandEye", calib_src)


if __name__ == "__main__":
    unittest.main()

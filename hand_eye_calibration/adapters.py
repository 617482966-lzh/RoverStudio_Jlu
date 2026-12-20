# -*- coding: utf-8 -*-
"""Lightweight Adapter wrappers & Function 1 bidirectional safety interlocks/guards.

Reuses existing workspace drivers strictly read-only without rewriting any
serial, Modbus-RTU, CAN/SDO, or RealSense SDK low-level code:
- Chassis control: ``chassis_control.ControlSession`` via ``ChassisBridge`` / ``MockChassisBridge``.
- Penetrometer Z-axis: ``pen.penetration_motor_control.PenetrationMotorController`` +
  ``pen.serial_bus.SharedSerialBus`` via ``RS485ZAxisAdapter`` / ``MockZAxisAdapter``.
- 3D Camera: ``RealSenseRGBDCamera`` (``rs.align(rs.stream.color)``), ``d455f_v1``,
  or ``SyntheticChessboardCamera`` for offline simulation.
"""

from __future__ import annotations

import configparser
from dataclasses import dataclass, field
from functools import wraps
import logging
import math
from pathlib import Path
import sys
import threading
import time
from typing import Any, Callable, Iterable

import cv2
import numpy as np

PROJECT_ROOT = Path(__file__).resolve().parent.parent

from .geometry_utils import (
    CameraIntrinsics,
    invert_se3,
    make_mount_a_rotation_from_euler_deg,
    make_se3,
    validate_se3_transform,
)
from .hardware_interfaces import (
    ChassisBridge,
    MockChassisBridge,
    MockZAxisAdapter,
    OdomPose,
    RGBDFrame,
    RS485ZAxisAdapter,
    RealSenseRGBDCamera,
    UpperLimitInterlockError,
    quantize_chassis_cmd,
)
from .imu_heading import (
    D455fImuHeadingAdapter,
    HeadingHoldController,
    ImuHeadingConfig,
    ImuHeadingState,
    MockImuHeadingAdapter,
)

logger = logging.getLogger(__name__)


class SafetyInterlockError(UpperLimitInterlockError):
    """Raised whenever bidirectional chassis/Z-axis/vision safety interlock rejects motion."""


@dataclass(frozen=True)
class ChassisOdomState:
    """Chassis pose, signed cumulative travel, velocity, and stationary status."""

    x_mm: float
    y_mm: float
    yaw_rad: float
    cumulative_mm: float
    vx_mm_s: float
    wz_rad_s: float
    stationary: bool
    valid: bool
    timestamp_s: float
    odom_source: str = "legacy_vx_mm_s"
    stale_wheels: tuple[str, ...] = ()


@dataclass(frozen=True)
class PenStatus:
    """Z-axis penetrometer encoder stroke and upper-limit status."""

    position_mm: float | None
    upper_limit_triggered: bool
    moving: bool
    fresh: bool
    detail: str
    timestamp_s: float


@dataclass(frozen=True)
class AlignedRGBD:
    """Color-aligned RGB-D image pair with aligned color camera intrinsics."""

    color_bgr: np.ndarray
    depth_mm: np.ndarray
    fx: float
    fy: float
    cx: float
    cy: float
    width: int
    height: int
    coeffs: tuple[float, float, float, float, float] = (0.0, 0.0, 0.0, 0.0, 0.0)
    timestamp_s: float = 0.0
    frame_number: int = 0

    def to_intrinsics(self) -> CameraIntrinsics:
        return CameraIntrinsics(
            width=int(self.width),
            height=int(self.height),
            fx=float(self.fx),
            fy=float(self.fy),
            cx=float(self.cx),
            cy=float(self.cy),
            coeffs=self.coeffs,
        )


def _sleep_or_step(dt_s: float, step_hook: Callable[[float], None] | None) -> None:
    dt = max(0.0, float(dt_s))
    if dt <= 0.0:
        return
    if step_hook is not None:
        step_hook(dt)
    else:
        time.sleep(dt)


class ChassisAdapter:
    """Lightweight adapter over `ChassisBridge` / `MockChassisBridge` (no protocol rewrite)."""

    def __init__(
        self,
        backend: ChassisBridge | MockChassisBridge | Any,
        *,
        step_hook: Callable[[float], None] | None = None,
        odom_stale_timeout_s: float = 0.5,
        imu_heading: Any | None = None,
        imu_cfg: ImuHeadingConfig | None = None,
        cmd_vx_sign: float = 1.0,
        odom_vx_sign: float = 1.0,
        distance_scale: float = 1.0,
    ) -> None:
        self.backend = backend
        self.step_hook = step_hook
        self.odom_stale_timeout_s = float(odom_stale_timeout_s)
        self.imu_heading = imu_heading
        self.imu_cfg = imu_cfg or ImuHeadingConfig()
        self._stationary_vx_tol_mm_s = 2.0
        self._stationary_wz_tol_rad_s = 0.005
        self.cmd_vx_sign = 1.0
        self.odom_vx_sign = 1.0
        self.distance_scale = 1.0
        self.configure_linear_calibration(
            cmd_vx_sign=cmd_vx_sign,
            odom_vx_sign=odom_vx_sign,
            distance_scale=distance_scale,
        )

    @staticmethod
    def _validate_sign(val: float, name: str) -> float:
        fval = float(val)
        if fval not in (-1.0, 1.0):
            raise ValueError(f"{name} must be +1.0 or -1.0, got {val}")
        return fval

    def configure_linear_calibration(
        self,
        *,
        cmd_vx_sign: float | None = None,
        odom_vx_sign: float | None = None,
        distance_scale: float | None = None,
    ) -> None:
        if cmd_vx_sign is not None:
            self.cmd_vx_sign = self._validate_sign(cmd_vx_sign, "cmd_vx_sign")
        if odom_vx_sign is not None:
            self.odom_vx_sign = self._validate_sign(odom_vx_sign, "odom_vx_sign")
        if distance_scale is not None:
            scale = float(distance_scale)
            if not math.isfinite(scale) or scale < 0.2 or scale > 5.0:
                raise ValueError(f"distance_scale must be within [0.2, 5.0], got {distance_scale}")
            self.distance_scale = scale

    def set_imu_heading(
        self, imu_heading: Any | None, imu_cfg: ImuHeadingConfig | None = None
    ) -> None:
        self.imu_heading = imu_heading
        if imu_cfg is not None:
            self.imu_cfg = imu_cfg

    def get_imu_state(self) -> ImuHeadingState | None:
        if self.imu_heading is None:
            return None
        return self.imu_heading.get_state()

    def get_odom_state(self) -> ChassisOdomState:
        pose: OdomPose = self.backend.get_odom_pose(stale_timeout_s=self.odom_stale_timeout_s)
        lin_k = float(self.odom_vx_sign) * float(self.distance_scale)
        x_mm = float(pose.x_mm) * lin_k
        y_mm = float(pose.y_mm) * lin_k
        vx_mm_s = float(pose.vx_m_s) * 1000.0 * lin_k
        wz_rad_s = float(pose.wz_rad_s)
        stationary = bool(
            pose.valid
            and abs(vx_mm_s) <= self._stationary_vx_tol_mm_s
            and abs(wz_rad_s) <= self._stationary_wz_tol_rad_s
        )
        return ChassisOdomState(
            x_mm=x_mm,
            y_mm=y_mm,
            yaw_rad=float(pose.yaw_rad),
            cumulative_mm=x_mm,
            vx_mm_s=vx_mm_s,
            wz_rad_s=wz_rad_s,
            stationary=stationary,
            valid=bool(pose.valid),
            timestamp_s=float(pose.timestamp_s),
            odom_source=str(getattr(pose, "odom_source", "legacy_vx_mm_s")),
            stale_wheels=tuple(getattr(pose, "stale_wheels", ()) or ()),
        )

    def is_stationary(self) -> bool:
        return self.get_odom_state().stationary

    def set_velocity_mm_s(
        self,
        vx_mm_s: float,
        wz_rad_s: float = 0.0,
        duration_s: float = 0.6,
    ) -> tuple[float, float]:
        vx_m_s = (float(vx_mm_s) * float(self.cmd_vx_sign)) / 1000.0
        vx_q, wz_q = quantize_chassis_cmd(vx_m_s, float(wz_rad_s))
        if vx_q == 0.0 and wz_q == 0.0:
            self.backend.stop()
            return 0.0, 0.0
        sent_vx, sent_wz = self.backend.send_velocity(vx_q, wz_q, duration=duration_s)
        return float(sent_vx) * float(self.cmd_vx_sign) * 1000.0, float(sent_wz)

    def brake_and_lock(self, settle_s: float = 0.3) -> ChassisOdomState:
        self.backend.stop()
        if settle_s > 0.0:
            _sleep_or_step(settle_s, self.step_hook)
        return self.get_odom_state()

    def zero_odom(self) -> None:
        if hasattr(self.backend, "zero_odom"):
            self.backend.zero_odom()

    def move_linear_distance_mm(
        self,
        distance_mm: float,
        speed_mm_s: float = 35.0,
        *,
        pos_tol_mm: float = 1.5,
        settle_s: float = 0.3,
        control_period_s: float = 0.05,
        timeout_s: float | None = None,
        abort_check: Callable[[], bool] | None = None,
        use_imu_heading: bool | None = None,
        target_yaw_rad: float | None = None,
        on_progress: Callable[[dict[str, Any]], None] | None = None,
    ) -> dict[str, Any]:
        """Drive straight by `distance_mm` (+ forward / - reverse) using existing velocity, odom & optional IMU hold."""
        target_dist = float(distance_mm)
        speed_mag = abs(float(speed_mm_s))
        if abs(target_dist) <= pos_tol_mm or speed_mag <= 0.0:
            self.brake_and_lock(settle_s=0.0)
            st = self.get_odom_state()
            return {
                "target_mm": target_dist,
                "actual_odom_mm": 0.0,
                "elapsed_s": 0.0,
                "stationary": st.stationary,
                "odom_source": st.odom_source,
                "stale_wheels": list(st.stale_wheels),
                "imu_heading_used": False,
                "imu_target_yaw_deg": None,
                "imu_final_yaw_err_deg": None,
                "imu_max_abs_yaw_err_deg": None,
                "imu_fallback_reason": None,
            }

        abs_target = abs(target_dist)
        eff_timeout_s = (
            float(timeout_s)
            if timeout_s is not None
            else max(40.0, (abs_target / max(speed_mag, 1.0)) * 2.5 + 15.0)
        )

        start = self.get_odom_state()
        if not start.valid:
            raise RuntimeError("Chassis odometry is stale/invalid; cannot execute linear move.")

        want_imu = (
            bool(self.imu_heading is not None and self.imu_cfg.enabled)
            if use_imu_heading is None
            else bool(use_imu_heading and self.imu_heading is not None)
        )
        imu_used = False
        ref_yaw_rad: float | None = None
        heading_ctrl: HeadingHoldController | None = None
        imu_fallback_reason: str | None = None
        max_abs_yaw_err_deg = 0.0
        last_yaw_err_deg = 0.0

        if want_imu and self.imu_heading is not None:
            imu_st: ImuHeadingState = self.imu_heading.get_state()
            if (
                imu_st.fresh
                and not imu_st.calibrated
                and hasattr(self.imu_heading, "wait_until_calibrated")
            ):
                self.imu_heading.wait_until_calibrated(timeout_s=1.0, abort_check=abort_check)
                imu_st = self.imu_heading.get_state()
            if imu_st.valid and imu_st.fresh and imu_st.calibrated:
                ref_yaw_rad = (
                    float(target_yaw_rad) if target_yaw_rad is not None else float(imu_st.yaw_rad)
                )
                heading_ctrl = HeadingHoldController(self.imu_cfg)
                heading_ctrl.reset(ref_yaw_rad)
                imu_used = True
            else:
                imu_fallback_reason = str(imu_st.detail or "imu_not_ready")
                logger.warning(
                    "IMU heading hold requested but IMU not ready (%s); falling back to open-loop straight.",
                    imu_fallback_reason,
                )

        c0 = math.cos(start.yaw_rad)
        s0 = math.sin(start.yaw_rad)
        sign = 1.0 if target_dist >= 0.0 else -1.0
        wrong_dir_limit_mm = max(8.0, float(pos_tol_mm) * 4.0)

        sim_elapsed = 0.0
        t0 = time.monotonic()
        last_traveled = 0.0
        last_progress_t = -1.0

        try:
            while True:
                if abort_check is not None and abort_check():
                    self.backend.stop()
                    raise RuntimeError("Motion aborted by emergency stop.")
                cur = self.get_odom_state()
                if not cur.valid:
                    self.backend.stop()
                    raise RuntimeError("Chassis odometry became invalid during linear move.")

                dx = cur.x_mm - start.x_mm
                dy = cur.y_mm - start.y_mm
                signed_proj = dx * c0 + dy * s0
                last_traveled = signed_proj
                remaining = target_dist - signed_proj

                if sign * signed_proj < -wrong_dir_limit_mm:
                    self.backend.stop()
                    raise RuntimeError(
                        f"底盘里程方向异常已自动急停：目标 {target_dist:+.1f} mm，实测里程 {signed_proj:+.1f} mm"
                        "（可能底盘前后方向或里程计正负号配置反向，请检查“底盘方向模式”）。"
                    )

                if sign * remaining <= pos_tol_mm:
                    break

                elapsed = sim_elapsed if self.step_hook is not None else (time.monotonic() - t0)
                if elapsed > eff_timeout_s:
                    self.backend.stop()
                    raise TimeoutError(
                        f"Linear chassis move timed out at {signed_proj:.1f}/{target_dist:.1f} mm."
                    )

                wz_cmd = 0.0
                if imu_used and heading_ctrl is not None and self.imu_heading is not None:
                    cur_imu = self.imu_heading.get_state()
                    wz_cmd, h_diag = heading_ctrl.compute_wz_rad_s(cur_imu, control_period_s)
                    last_yaw_err_deg = float(h_diag.get("yaw_err_deg", 0.0))
                    max_abs_yaw_err_deg = max(max_abs_yaw_err_deg, abs(last_yaw_err_deg))
                    if not h_diag.get("active", False) and imu_fallback_reason is None:
                        imu_fallback_reason = str(h_diag.get("reason", "imu_inactive"))
                        logger.warning(
                            "IMU heading hold degraded to open-loop straight during move: %s",
                            imu_fallback_reason,
                        )

                cmd_mag = min(speed_mag, max(8.0, abs(remaining) * 1.2))
                if on_progress is not None and (elapsed - last_progress_t >= 0.15 or last_progress_t < 0.0):
                    last_progress_t = elapsed
                    on_progress(
                        {
                            "stage": "moving",
                            "target_mm": target_dist,
                            "traveled_mm": float(signed_proj),
                            "remaining_mm": float(remaining),
                            "cmd_vx_mm_s": float(sign * cmd_mag),
                            "stale_wheels": list(cur.stale_wheels),
                        }
                    )
                self.set_velocity_mm_s(sign * cmd_mag, wz_cmd, duration_s=5.0)
                _sleep_or_step(control_period_s, self.step_hook)
                sim_elapsed += control_period_s
        finally:
            self.backend.stop()

        final_state = self.brake_and_lock(settle_s=settle_s)
        dx_f = final_state.x_mm - start.x_mm
        dy_f = final_state.y_mm - start.y_mm
        actual_proj = dx_f * c0 + dy_f * s0
        return {
            "target_mm": target_dist,
            "actual_odom_mm": float(actual_proj),
            "last_loop_mm": float(last_traveled),
            "elapsed_s": float(sim_elapsed if self.step_hook is not None else (time.monotonic() - t0)),
            "stationary": final_state.stationary,
            "odom_source": final_state.odom_source,
            "stale_wheels": list(final_state.stale_wheels),
            "imu_heading_used": bool(imu_used),
            "imu_target_yaw_deg": float(math.degrees(ref_yaw_rad)) if ref_yaw_rad is not None else None,
            "imu_final_yaw_err_deg": float(last_yaw_err_deg) if imu_used else None,
            "imu_max_abs_yaw_err_deg": float(max_abs_yaw_err_deg) if imu_used else None,
            "imu_fallback_reason": imu_fallback_reason,
        }


class PenetrometerAdapter:
    """Lightweight adapter over `RS485ZAxisAdapter` / `MockZAxisAdapter` / `PenetrationMotorController`."""

    def __init__(
        self,
        backend: RS485ZAxisAdapter | MockZAxisAdapter | Any,
        *,
        limit_mode: str = "auto",
        upper_limit_reader: Callable[[], bool] | None = None,
        top_tol_mm: float = 0.5,
        driver_max_speed_mm_s: float | None = None,
        step_hook: Callable[[float], None] | None = None,
    ) -> None:
        self.backend = backend
        self.upper_limit_reader = upper_limit_reader
        self.top_tol_mm = float(top_tol_mm)
        self.step_hook = step_hook
        self.speed_clamp_events: list[dict[str, float]] = []

        if limit_mode == "auto":
            if isinstance(backend, MockZAxisAdapter):
                self.limit_mode = "mock"
            elif isinstance(backend, RS485ZAxisAdapter) or hasattr(backend, "read_upper_limit_switch"):
                self.limit_mode = "encoder_and_di"
            elif upper_limit_reader is not None:
                self.limit_mode = "encoder_and_di"
            else:
                self.limit_mode = "modbus_di"
        else:
            self.limit_mode = str(limit_mode)

        # PenetrationMotorController (pen/penetration_motor_control/controller.py) enforces
        # |RPM| <= 3000 with RPM_PER_MM_S = 300.0 => hardware max 10.0 mm/s.
        if driver_max_speed_mm_s is not None:
            self.driver_max_speed_mm_s = float(driver_max_speed_mm_s)
        elif (
            isinstance(backend, RS485ZAxisAdapter)
            or getattr(backend, "ctrl", None) is not None
            or hasattr(backend, "RPM_PER_MM_S")
        ):
            self.driver_max_speed_mm_s = 10.0
        else:
            self.driver_max_speed_mm_s = 60.0

    def _effective_speed(self, requested_mm_s: float, context: str) -> float:
        req = abs(float(requested_mm_s))
        if req <= self.driver_max_speed_mm_s:
            return req
        logger.warning(
            "%s requested %.2f mm/s; clamping to existing driver ceiling %.2f mm/s.",
            context,
            req,
            self.driver_max_speed_mm_s,
        )
        self.speed_clamp_events.append(
            {"requested_mm_s": req, "clamped_mm_s": self.driver_max_speed_mm_s}
        )
        return self.driver_max_speed_mm_s

    def _read_hw_limit_switch(self, pos_mm: float) -> bool:
        if self.upper_limit_reader is not None:
            return bool(self.upper_limit_reader())
        if hasattr(self.backend, "read_upper_limit_switch"):
            return bool(self.backend.read_upper_limit_switch())
        if self.limit_mode == "encoder_zero_only":
            return abs(pos_mm) <= self.top_tol_mm
        raise RuntimeError(
            "No hardware upper-limit switch reader available (fail-closed; "
            "pass limit_mode='encoder_zero_only' explicitly if hardware DI is absent)."
        )

    def read_status(self) -> PenStatus:
        now = time.monotonic()
        moving = bool(getattr(self.backend, "z_moving", False))
        try:
            pos_mm = float(self.backend.get_position_mm())
            if self.limit_mode == "encoder_zero_only":
                hw_ok = pos_mm <= self.top_tol_mm and pos_mm >= -2.0
            else:
                hw_ok = self._read_hw_limit_switch(pos_mm)
        except Exception as exc:
            return PenStatus(
                position_mm=None,
                upper_limit_triggered=False,
                moving=True,
                fresh=False,
                detail=f"z_status_read_failed_fail_closed: {exc}",
                timestamp_s=now,
            )

        if self.limit_mode in ("encoder_and_di", "mock", "encoder_zero_only"):
            at_top = hw_ok and (-2.0 <= pos_mm <= self.top_tol_mm) and not moving
        elif self.limit_mode == "modbus_di":
            at_top = hw_ok and not moving
        else:
            at_top = False

        detail = (
            "top_safe_ok"
            if at_top
            else f"not_at_top_safe(pos={pos_mm:.2f}mm, hw_limit={hw_ok}, moving={moving})"
        )
        return PenStatus(
            position_mm=pos_mm,
            upper_limit_triggered=bool(hw_ok),
            moving=moving,
            fresh=True,
            detail=detail,
            timestamp_s=now,
        )

    def _wait_until_position(
        self,
        target_mm: float,
        *,
        pos_tol_mm: float = 0.3,
        poll_interval_s: float = 0.1,
        accel_grace_s: float = 0.12,
        timeout_s: float = 60.0,
        wait_until_stopped: bool = True,
        abort_check: Callable[[], bool] | None = None,
    ) -> float:
        _sleep_or_step(accel_grace_s, self.step_hook)
        t0 = time.monotonic()
        sim_elapsed = 0.0
        prev_pos: float | None = None

        while True:
            if abort_check is not None and abort_check():
                self.emergency_stop()
                raise RuntimeError("Motion aborted by emergency stop.")
            pos = float(self.backend.get_position_mm())
            if abs(pos - target_mm) <= pos_tol_mm:
                if not wait_until_stopped:
                    return pos
                if hasattr(self.backend, "step"):
                    if not bool(getattr(self.backend, "z_moving", False)):
                        return pos
                else:
                    if prev_pos is not None and abs(pos - prev_pos) <= 0.05:
                        if hasattr(self.backend, "stop"):
                            self.backend.stop()
                        return pos
            elapsed = sim_elapsed if self.step_hook is not None else (time.monotonic() - t0)
            if elapsed > timeout_s:
                self.emergency_stop()
                raise TimeoutError(f"Penetrometer timed out targeting {target_mm:.2f} mm (cur={pos:.2f}).")
            prev_pos = pos
            _sleep_or_step(poll_interval_s, self.step_hook)
            sim_elapsed += poll_interval_s

    def home_to_top(
        self,
        speed_mm_s: float = 35.0,
        *,
        pos_tol_mm: float = 0.3,
        poll_interval_s: float = 0.1,
        timeout_s: float | None = None,
        abort_check: Callable[[], bool] | None = None,
    ) -> PenStatus:
        eff_speed = self._effective_speed(speed_mm_s, "home_to_top")
        cur = float(self.backend.get_position_mm())
        eff_timeout_s = (
            float(timeout_s)
            if timeout_s is not None
            else max(60.0, abs(cur) / max(eff_speed, 0.1) * 1.6 + 20.0)
        )
        if hasattr(self.backend, "return_to_top"):
            self.backend.return_to_top(eff_speed)
        elif hasattr(self.backend, "return_to_encoder_zero"):
            self.backend.return_to_encoder_zero(eff_speed)
        else:
            if cur > 0.0:
                self.backend.move_distance_up(eff_speed, cur)
            elif cur < 0.0:
                self.backend.move_distance_down(eff_speed, abs(cur))

        self._wait_until_position(
            0.0,
            pos_tol_mm=pos_tol_mm,
            poll_interval_s=poll_interval_s,
            timeout_s=eff_timeout_s,
            wait_until_stopped=True,
            abort_check=abort_check,
        )
        return self.read_status()

    def jog_step_mm(
        self,
        step_mm: float = 0.5,
        speed_mm_s: float = 3.0,
        *,
        pos_tol_mm: float = 0.2,
        timeout_s: float | None = None,
        abort_check: Callable[[], bool] | None = None,
    ) -> float:
        delta = float(step_mm)
        if abs(delta) < 1e-6:
            return float(self.backend.get_position_mm())
        eff_speed = self._effective_speed(speed_mm_s, "jog_step_mm")
        eff_timeout_s = (
            float(timeout_s)
            if timeout_s is not None
            else max(60.0, abs(delta) / max(eff_speed, 0.1) * 1.6 + 20.0)
        )
        cur = float(self.backend.get_position_mm())
        target = cur + delta
        if delta > 0.0:
            self.backend.move_distance_down(eff_speed, abs(delta))
        else:
            self.backend.move_distance_up(eff_speed, abs(delta))
        return self._wait_until_position(
            target,
            pos_tol_mm=pos_tol_mm,
            timeout_s=eff_timeout_s,
            wait_until_stopped=True,
            abort_check=abort_check,
        )

    def move_to_position_mm(
        self,
        target_mm: float,
        speed_mm_s: float,
        *,
        pos_tol_mm: float = 0.3,
        poll_interval_s: float = 0.1,
        timeout_s: float | None = None,
        abort_check: Callable[[], bool] | None = None,
    ) -> float:
        eff_speed = self._effective_speed(speed_mm_s, "move_to_position_mm")
        cur = float(self.backend.get_position_mm())
        delta = float(target_mm) - cur
        if abs(delta) <= pos_tol_mm:
            return cur
        eff_timeout_s = (
            float(timeout_s)
            if timeout_s is not None
            else max(60.0, abs(delta) / max(eff_speed, 0.1) * 1.6 + 20.0)
        )
        if delta > 0.0:
            self.backend.move_distance_down(eff_speed, delta)
        else:
            self.backend.move_distance_up(eff_speed, abs(delta))
        return self._wait_until_position(
            float(target_mm),
            pos_tol_mm=pos_tol_mm,
            poll_interval_s=poll_interval_s,
            timeout_s=eff_timeout_s,
            wait_until_stopped=True,
            abort_check=abort_check,
        )

    def emergency_stop(self) -> None:
        if hasattr(self.backend, "emergency_stop"):
            self.backend.emergency_stop()
        elif hasattr(self.backend, "stop_motor"):
            self.backend.stop_motor(1)


class CameraAdapter:
    """Lightweight adapter over existing aligned RGB-D camera providers."""

    def __init__(self, camera_backend: RealSenseRGBDCamera | Any) -> None:
        self.backend = camera_backend

    def get_aligned_rgbd(self, timeout_ms: int = 5000) -> AlignedRGBD:
        if hasattr(self.backend, "read_aligned_frame"):
            frame: RGBDFrame = self.backend.read_aligned_frame(timeout_ms=timeout_ms)
            intr = frame.intrinsics
            return AlignedRGBD(
                color_bgr=frame.color_bgr,
                depth_mm=frame.depth_mm,
                fx=float(intr.fx),
                fy=float(intr.fy),
                cx=float(intr.cx),
                cy=float(intr.cy),
                width=int(intr.width),
                height=int(intr.height),
                coeffs=tuple(float(c) for c in intr.coeffs[:5]),
                timestamp_s=float(frame.timestamp_s),
                frame_number=int(frame.frame_number),
            )
        if callable(self.backend):
            raw = self.backend()
            if isinstance(raw, AlignedRGBD):
                return raw
            raise TypeError("Custom camera callable must return AlignedRGBD.")
        raise TypeError(f"Unsupported camera backend: {type(self.backend)!r}")


class SafetyInterlockGuard:
    """Function 1: Bidirectional safety interlock + vision freeze controller (opt-in capable)."""

    def __init__(
        self,
        chassis: ChassisAdapter,
        pen: PenetrometerAdapter,
        *,
        top_safe_tol_mm: float = 0.5,
        interlock_enabled: bool = True,
    ) -> None:
        self.chassis = chassis
        self.pen = pen
        self.top_safe_tol_mm = float(top_safe_tol_mm)
        self._interlock_enabled = bool(interlock_enabled)
        self._lock = threading.RLock()
        self._vision_frozen = False
        self._freeze_callbacks: list[Callable[[bool], None]] = []
        self.audit_log: list[dict[str, Any]] = []

    @property
    def interlock_enabled(self) -> bool:
        with self._lock:
            return self._interlock_enabled

    def set_interlock_enabled(self, enabled: bool) -> None:
        with self._lock:
            new_val = bool(enabled)
            if self._interlock_enabled == new_val:
                return
            self._interlock_enabled = new_val
            self.audit_log.append(
                {
                    "timestamp_s": time.monotonic(),
                    "event": "interlock_enabled" if new_val else "interlock_disabled",
                    "detail": (
                        "Bidirectional chassis/Z interlock enabled"
                        if new_val
                        else "Bidirectional chassis/Z interlock disabled (free motion)"
                    ),
                }
            )
        if not new_val:
            self._set_vision_frozen(False, "interlock_disabled")

    @property
    def vision_frozen(self) -> bool:
        with self._lock:
            return self._vision_frozen

    def register_freeze_callback(self, callback: Callable[[bool], None]) -> None:
        with self._lock:
            self._freeze_callbacks.append(callback)

    def _set_vision_frozen(self, frozen: bool, reason: str) -> None:
        callbacks: list[Callable[[bool], None]] = []
        changed = False
        with self._lock:
            if self._vision_frozen != bool(frozen):
                self._vision_frozen = bool(frozen)
                changed = True
                callbacks = list(self._freeze_callbacks)
            self.audit_log.append(
                {
                    "timestamp_s": time.monotonic(),
                    "event": "vision_frozen" if self._vision_frozen else "vision_unfrozen",
                    "reason": reason,
                }
            )
        if changed:
            for cb in callbacks:
                cb(self._vision_frozen)

    def check_pen_at_top_safe(self) -> tuple[bool, PenStatus]:
        status = self.pen.read_status()
        ok = bool(
            status.fresh
            and not status.moving
            and status.position_mm is not None
            and (-2.0 <= status.position_mm <= self.top_safe_tol_mm)
            and status.upper_limit_triggered
        )
        return ok, status

    def assert_chassis_move_allowed(self, action_name: str = "chassis_move") -> PenStatus:
        if not self.interlock_enabled:
            if self.vision_frozen:
                self._set_vision_frozen(False, f"interlock_bypass_{action_name}")
            return self.pen.read_status()
        ok, status = self.check_pen_at_top_safe()
        if not ok:
            try:
                self.chassis.brake_and_lock(settle_s=0.0)
            except Exception:
                pass
            msg = (
                f"Bidirectional interlock blocked '{action_name}': penetrometer not at top safe "
                f"position (<= {self.top_safe_tol_mm:.2f} mm & upper limit active). Detail: {status.detail}"
            )
            with self._lock:
                self.audit_log.append(
                    {"timestamp_s": time.monotonic(), "event": "blocked_chassis", "detail": msg}
                )
            raise SafetyInterlockError(msg)
        return status

    def assert_pen_descend_allowed_and_freeze(self, action_name: str = "pen_descend") -> None:
        if not self.interlock_enabled:
            return
        odom = self.chassis.get_odom_state()
        if not odom.stationary:
            msg = (
                f"Bidirectional interlock blocked '{action_name}': chassis is not stationary & braked "
                f"(valid={odom.valid}, vx={odom.vx_mm_s:.1f} mm/s, wz={odom.wz_rad_s:.4f} rad/s)."
            )
            with self._lock:
                self.audit_log.append(
                    {"timestamp_s": time.monotonic(), "event": "blocked_pen", "detail": msg}
                )
            raise SafetyInterlockError(msg)
        self._set_vision_frozen(True, f"before_{action_name}")

    def try_unfreeze_vision_after_retract(self) -> PenStatus:
        if not self.interlock_enabled:
            if self.vision_frozen:
                self._set_vision_frozen(False, "interlock_disabled_after_retract")
            return self.pen.read_status()
        ok, status = self.check_pen_at_top_safe()
        if not ok:
            raise SafetyInterlockError(
                f"Cannot unfreeze vision / unlock chassis after retract: {status.detail}"
            )
        self._set_vision_frozen(False, "retracted_to_top_safe")
        return status


def require_pen_at_top_safe(method: Callable[..., Any]) -> Callable[..., Any]:
    """Decorator enforcing penetrometer top zero + upper limit before any chassis move."""

    @wraps(method)
    def wrapper(self: Any, *args: Any, **kwargs: Any) -> Any:
        self.guard.assert_chassis_move_allowed(method.__name__)
        return method(self, *args, **kwargs)

    return wrapper


def require_chassis_stopped_and_freeze_vision(method: Callable[..., Any]) -> Callable[..., Any]:
    """Decorator requiring braked chassis & setting `vision_frozen=True` before Z descent."""

    @wraps(method)
    def wrapper(self: Any, *args: Any, **kwargs: Any) -> Any:
        self.guard.assert_pen_descend_allowed_and_freeze(method.__name__)
        return method(self, *args, **kwargs)

    return wrapper


class GuardedChassisController:
    """Chassis facade applying `@require_pen_at_top_safe` to every motion method."""

    def __init__(self, chassis: ChassisAdapter, guard: SafetyInterlockGuard) -> None:
        self.chassis = chassis
        self.guard = guard

    def get_odom_state(self) -> ChassisOdomState:
        return self.chassis.get_odom_state()

    def is_stationary(self) -> bool:
        return self.chassis.is_stationary()

    def zero_odom(self) -> None:
        self.chassis.zero_odom()

    def configure_linear_calibration(
        self,
        *,
        cmd_vx_sign: float | None = None,
        odom_vx_sign: float | None = None,
        distance_scale: float | None = None,
    ) -> None:
        self.chassis.configure_linear_calibration(
            cmd_vx_sign=cmd_vx_sign,
            odom_vx_sign=odom_vx_sign,
            distance_scale=distance_scale,
        )

    def get_imu_state(self) -> ImuHeadingState | None:
        return self.chassis.get_imu_state()

    def brake_and_lock(self, settle_s: float = 0.3) -> ChassisOdomState:
        return self.chassis.brake_and_lock(settle_s=settle_s)

    def set_velocity_mm_s(
        self,
        vx_mm_s: float,
        wz_rad_s: float = 0.0,
        duration_s: float = 0.6,
    ) -> tuple[float, float]:
        vx_q, wz_q = quantize_chassis_cmd(float(vx_mm_s) / 1000.0, float(wz_rad_s))
        if vx_q == 0.0 and wz_q == 0.0:
            self.chassis.brake_and_lock(settle_s=0.0)
            return 0.0, 0.0
        return self._command_nonzero_velocity_mm_s(vx_mm_s, wz_rad_s, duration_s)

    @require_pen_at_top_safe
    def _command_nonzero_velocity_mm_s(
        self,
        vx_mm_s: float,
        wz_rad_s: float,
        duration_s: float,
    ) -> tuple[float, float]:
        return self.chassis.set_velocity_mm_s(vx_mm_s, wz_rad_s, duration_s=duration_s)

    @require_pen_at_top_safe
    def move_linear_distance_mm(
        self,
        distance_mm: float,
        speed_mm_s: float = 35.0,
        **kwargs: Any,
    ) -> dict[str, Any]:
        return self.chassis.move_linear_distance_mm(distance_mm, speed_mm_s=speed_mm_s, **kwargs)


class GuardedPenController:
    """Penetrometer facade enforcing braked chassis + `vision_frozen` before leaving top."""

    def __init__(self, pen: PenetrometerAdapter, guard: SafetyInterlockGuard) -> None:
        self.pen = pen
        self.guard = guard

    def read_status(self) -> PenStatus:
        return self.pen.read_status()

    def emergency_stop(self) -> None:
        self.pen.emergency_stop()

    @require_chassis_stopped_and_freeze_vision
    def jog_step_mm(self, step_mm: float = 0.5, speed_mm_s: float = 3.0, **kwargs: Any) -> float:
        return self.pen.jog_step_mm(step_mm=step_mm, speed_mm_s=speed_mm_s, **kwargs)

    @require_chassis_stopped_and_freeze_vision
    def move_to_position_mm(
        self,
        target_mm: float,
        speed_mm_s: float,
        **kwargs: Any,
    ) -> float:
        return self.pen.move_to_position_mm(target_mm, speed_mm_s, **kwargs)

    def home_to_top(self, speed_mm_s: float = 35.0, **kwargs: Any) -> PenStatus:
        self.pen.home_to_top(speed_mm_s=speed_mm_s, **kwargs)
        return self.guard.try_unfreeze_vision_after_retract()


def make_gp290_default_extrinsics(
    pitch_down_deg: float = 40.0,
    yaw_deg: float = 0.0,
    roll_deg: float = 0.0,
    t_c2v_mm: tuple[float, float, float] = (-240.0, 10.0, 450.0),
) -> np.ndarray:
    """Build a realistic Mount A `T_C2V` covering GP290 across 250~530 mm reverse stops."""
    R = make_mount_a_rotation_from_euler_deg(pitch_down_deg, yaw_deg=yaw_deg, roll_deg=roll_deg)
    return make_se3(R, np.asarray(t_c2v_mm, dtype=np.float64))


class SyntheticChessboardCamera:
    """Offline RGB-D simulator rendering `GP290 12*9-20` flat on `Z_O = board_thickness_mm`.

    Canonical ground orientation:
    - Inner corner `C7 (row=0, col=7)` sits at `(0.0, 0.0, board_thickness_mm)` in `{O}`.
    - `col 0..10` spans left->right in image (`-Y_O` direction, `200.0 mm`).
    - `row 0..7` spans bottom->top in image (`+X_O` away from rover, `140.0 mm`).
    """

    def __init__(
        self,
        *,
        pattern_cols: int = 11,
        pattern_rows: int = 8,
        square_size_mm: float = 20.0,
        ref_row: int = 0,
        ref_col: int = 7,
        board_thickness_mm: float = 0.0,
        intrinsics: CameraIntrinsics | None = None,
        T_C2V: np.ndarray | None = None,
        pose_provider: Callable[[], tuple[float, float, float]] | None = None,
        depth_noise_std_mm: float = 0.0,
        anomaly_height_mm: float = 0.0,
        corrupt_view: bool = False,
        seed: int = 123,
    ) -> None:
        self.pattern_cols = int(pattern_cols)
        self.pattern_rows = int(pattern_rows)
        self.square_size_mm = float(square_size_mm)
        self.ref_row = int(ref_row)
        self.ref_col = int(ref_col)
        self.board_thickness_mm = float(board_thickness_mm)
        self.intrinsics = intrinsics or CameraIntrinsics(
            width=1280, height=720, fx=910.0, fy=910.0, cx=640.0, cy=360.0
        )
        self.T_C2V = (
            np.asarray(T_C2V, dtype=np.float64)
            if T_C2V is not None
            else make_gp290_default_extrinsics()
        )
        validate_se3_transform(self.T_C2V)
        self.T_V2C = invert_se3(self.T_C2V)
        self.pose_provider = pose_provider or (lambda: (0.0, 0.0, 0.0))
        self.depth_noise_std_mm = float(depth_noise_std_mm)
        self.anomaly_height_mm = float(anomaly_height_mm)
        self.corrupt_view = bool(corrupt_view)
        self.rng = np.random.default_rng(seed)
        self._frame_seq = 0

        # Render exact (cols+1) x (rows+1) checkerboard texture at 2.0 px/mm + 20 mm white margin
        self.px_per_mm = 2.0
        sq_w = self.pattern_cols + 1  # 12 squares
        sq_h = self.pattern_rows + 1  # 9 squares
        sq_px = int(round(self.square_size_mm * self.px_per_mm))
        margin_px = int(round(20.0 * self.px_per_mm))
        tex = np.full((sq_h * sq_px + 2 * margin_px, sq_w * sq_px + 2 * margin_px), 255, dtype=np.uint8)
        for r in range(sq_h):
            for c in range(sq_w):
                if (r + c) % 2 == 0:
                    y0 = margin_px + r * sq_px
                    x0 = margin_px + c * sq_px
                    tex[y0 : y0 + sq_px, x0 : x0 + sq_px] = 20
        self._board_bgr = cv2.cvtColor(tex, cv2.COLOR_GRAY2BGR)
        self._margin_px = margin_px

        # Texture coords of reference corner C7 (row=0 -> bottom image row index r_img = rows - 1)
        r_img_ref = self.pattern_rows - 1 - self.ref_row
        c_img_ref = self.ref_col
        ref_x_tex_mm = (c_img_ref + 1) * self.square_size_mm
        ref_y_tex_mm = (r_img_ref + 1) * self.square_size_mm

        # Board->World: +x_tex -> -Y_O (right), +y_tex -> -X_O (toward vehicle), +z_tex -> -Z_O
        R_b2o = np.array(
            [
                [0.0, -1.0, 0.0],
                [-1.0, 0.0, 0.0],
                [0.0, 0.0, -1.0],
            ],
            dtype=np.float64,
        )
        p_ref_b = np.array([ref_x_tex_mm, ref_y_tex_mm, 0.0], dtype=np.float64)
        p_ref_o = np.array([0.0, 0.0, self.board_thickness_mm], dtype=np.float64)
        t_b2o = p_ref_o - R_b2o @ p_ref_b
        self._T_b2o = make_se3(R_b2o, t_b2o)

        self._scale_mat = np.array(
            [
                [1.0 / self.px_per_mm, 0.0, (0.5 - self._margin_px) / self.px_per_mm],
                [0.0, 1.0 / self.px_per_mm, (0.5 - self._margin_px) / self.px_per_mm],
                [0.0, 0.0, 1.0],
            ],
            dtype=np.float64,
        )
        self._K = self.intrinsics.camera_matrix()
        W, H = self.intrinsics.width, self.intrinsics.height
        self._bg_template = np.full((H, W, 3), (210, 212, 215), dtype=np.uint8)

        # Precompute depth map for plane Z_V = board_thickness_mm + anomaly_height_mm
        u_grid, v_grid = np.meshgrid(np.arange(W, dtype=np.float64), np.arange(H, dtype=np.float64))
        rx = (u_grid - self.intrinsics.cx) / self.intrinsics.fx
        ry = (v_grid - self.intrinsics.cy) / self.intrinsics.fy
        R_C2V = self.T_C2V[:3, :3]
        d_V_z = R_C2V[2, 0] * rx + R_C2V[2, 1] * ry + R_C2V[2, 2]
        plane_z_v = self.board_thickness_mm + self.anomaly_height_mm
        o_V_z_eff = float(self.T_C2V[2, 3]) - plane_z_v
        down_mask = d_V_z < -1e-3
        z_cam = np.zeros((H, W), dtype=np.float64)
        z_cam[down_mask] = (-o_V_z_eff) / d_V_z[down_mask]
        valid = down_mask & (z_cam > 30.0) & (z_cam < 5000.0)
        base_depth = np.zeros((H, W), dtype=np.float32)
        base_depth[valid] = z_cam[valid].astype(np.float32)
        self._base_depth_mm = base_depth
        self._valid_depth_mask = valid

    def read_aligned_frame(self, timeout_ms: int = 5000) -> RGBDFrame:
        self._frame_seq += 1
        W, H = self.intrinsics.width, self.intrinsics.height
        x_mm, y_mm, yaw_rad = self.pose_provider()
        c, s = math.cos(yaw_rad), math.sin(yaw_rad)
        T_v2o = make_se3(
            np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64),
            np.array([x_mm, y_mm, 0.0], dtype=np.float64),
        )
        T_b2c = self.T_V2C @ invert_se3(T_v2o) @ self._T_b2o
        H_tex2img = self._K @ np.column_stack([T_b2c[:3, 0], T_b2c[:3, 1], T_b2c[:3, 3]]) @ self._scale_mat

        warped = self._bg_template.copy()
        cv2.warpPerspective(
            self._board_bgr,
            H_tex2img,
            (W, H),
            dst=warped,
            borderMode=cv2.BORDER_TRANSPARENT,
            flags=cv2.INTER_LINEAR,
        )
        if self.corrupt_view:
            cv2.rectangle(warped, (0, 0), (W, H), (30, 30, 30), -1)

        depth_mm = self._base_depth_mm.copy()
        if self.depth_noise_std_mm > 0.0:
            noise = self.rng.standard_normal(size=(H, W), dtype=np.float32) * np.float32(
                self.depth_noise_std_mm
            )
            depth_mm[self._valid_depth_mask] = np.maximum(
                0.0, depth_mm[self._valid_depth_mask] + noise[self._valid_depth_mask]
            )

        return RGBDFrame(
            color_bgr=warped,
            depth_mm=depth_mm,
            intrinsics=self.intrinsics,
            timestamp_s=time.monotonic(),
            frame_number=self._frame_seq,
        )

    def close(self) -> None:
        return None


def _read_ini_port_memory(ini_path: Path | None = None) -> dict[str, str]:
    """Read optional ``[ports]`` session memory from ``fusion_control/rover_fusion_control.ini``."""
    cfg_path = ini_path or (PROJECT_ROOT / "fusion_control" / "rover_fusion_control.ini")
    result = {
        "last_chassis_port": "",
        "last_chassis_hwid": "",
        "last_pen_port": "",
        "last_pen_hwid": "",
    }
    if not cfg_path.is_file():
        return result
    parser = configparser.ConfigParser()
    try:
        parser.read(cfg_path, encoding="utf-8")
    except Exception as exc:
        logger.warning("Failed to read port memory from %s: %s", cfg_path, exc)
        return result
    if not parser.has_section("ports"):
        return result
    for key in tuple(result.keys()):
        if parser.has_option("ports", key):
            raw = parser.get("ports", key)
            result[key] = raw.strip().strip('"').strip("'")
    return result


def auto_resolve_hardware_ports(
    chassis_port: str = "",
    pen_port: str = "",
    *,
    ini_path: Path | None = None,
    ports_provider: Callable[[], Iterable[Any]] | None = None,
) -> dict[str, Any]:
    """Resolve chassis & Z-axis COM ports reusing ``fusion_control.port_selector``."""
    root_str = str(PROJECT_ROOT)
    if root_str not in sys.path:
        sys.path.insert(0, root_str)

    from fusion_control.port_selector import (
        choose_chassis_port,
        choose_pen_port,
        rank_and_format_ports,
    )

    if ports_provider is not None:
        ports = list(ports_provider())
    else:
        from serial.tools.list_ports import comports

        ports = list(comports())

    mem = _read_ini_port_memory(ini_path)
    ranked = rank_and_format_ports(ports)
    label_by_dev = {dev.upper(): label for dev, label, _rec in ranked}
    available_ports = [(dev, label) for dev, label, _rec in ranked]

    req_chassis = (chassis_port or "").strip()
    req_pen = (pen_port or "").strip()
    chassis_auto = not bool(req_chassis)
    pen_auto = not bool(req_pen)

    resolved_chassis = req_chassis or (
        choose_chassis_port(
            ports,
            last_port=mem["last_chassis_port"],
            last_hwid=mem["last_chassis_hwid"],
        )
        or ""
    )
    resolved_pen = req_pen or (
        choose_pen_port(
            ports,
            exclude_port=resolved_chassis,
            last_port=mem["last_pen_port"],
            last_hwid=mem["last_pen_hwid"],
        )
        or ""
    )

    missing: list[str] = []
    if not resolved_chassis:
        missing.append("chassis (--chassis-port)")
    if not resolved_pen:
        missing.append("penetrometer (--pen-port)")

    if missing:
        ports_desc = (
            "\n  - ".join(label for _dev, label in available_ports)
            if available_ports
            else "none"
        )
        prefix = "\n  - " if available_ports else " "
        raise ValueError(
            f"Could not resolve COM port(s) for {', '.join(missing)}.\n"
            f"Detected COM ports:{prefix}{ports_desc}\n"
            "Please plug in chassis (CH9102 / COM9) and RS-485 penetrometer (CH344 SERIAL-B / COM5), "
            "pass --chassis-port ... --pen-port ..., or run with --mock for an offline dry-run."
        )

    return {
        "chassis_port": resolved_chassis,
        "pen_port": resolved_pen,
        "chassis_auto": chassis_auto,
        "pen_auto": pen_auto,
        "chassis_label": label_by_dev.get(resolved_chassis.upper(), resolved_chassis),
        "pen_label": label_by_dev.get(resolved_pen.upper(), resolved_pen),
        "available_ports": available_ports,
    }


def resolve_interactive_limit_mode(
    requested_mode: str,
    pen_backend: Any,
    *,
    limit_reg: int = 0x0009,
    top_tol_mm: float = 0.5,
    is_tty: bool | None = None,
    input_fn: Callable[[str], str] = input,
) -> str:
    """Resolve CLI ``--limit-mode`` safely while keeping library ``PenetrometerAdapter`` fail-closed."""
    if requested_mode != "auto":
        return str(requested_mode)
    if isinstance(pen_backend, MockZAxisAdapter):
        return "mock"
    if not (
        hasattr(pen_backend, "read_upper_limit_switch")
        and hasattr(pen_backend, "get_position_mm")
    ):
        return str(requested_mode)

    try:
        pos_mm = float(pen_backend.get_position_mm())
    except Exception as exc:
        logger.warning("Failed reading Z encoder position during limit probe: %s", exc)
        return "encoder_and_di"

    di_err = ""
    try:
        di_ok = bool(pen_backend.read_upper_limit_switch())
    except Exception as exc:
        di_ok = False
        di_err = f" ({exc})"

    if di_ok:
        return "encoder_and_di"

    interactive = sys.stdin.isatty() if is_tty is None else bool(is_tty)
    if interactive and (-2.0 <= pos_mm <= float(top_tol_mm)):
        print(
            f"[LIMIT-PROBE WARNING] Z encoder reads {pos_mm:.2f} mm (top zero <= {top_tol_mm:.2f} mm), "
            f"but DI register 0x{int(limit_reg):04X} Bit0 returned inactive/unreadable{di_err}. "
            "(Note: pen/README.md documents no physical proximity switch wired on the current lab rig.)"
        )
        ans = input_fn(
            "Visually confirm the Z-axis probe is physically at top zero 0.0 mm. "
            "Enter 'y' to proceed in software encoder-zero interlock mode (encoder_zero_only), "
            "or press ENTER to abort [n]: "
        ).strip().lower()
        if ans in ("y", "yes"):
            return "encoder_zero_only"
        raise SafetyInterlockError(
            "Aborted: physical upper-limit DI switch not active at top. "
            f"Check DI wiring at --limit-reg 0x{int(limit_reg):04X} or pass "
            "--limit-mode encoder_zero_only after confirming probe is physically at 0.0 mm."
        )

    return "encoder_and_di"

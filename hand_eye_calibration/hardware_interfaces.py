# -*- coding: utf-8 -*-
"""Hardware adapters, fail-closed safety interlocks, and deterministic mocks.

Reuses existing workspace drivers read-only:
- Chassis control & telemetry: ``chassis_control.ControlSession`` (115200 8N1)
- Z-axis RS-485 penetrometer: ``pen/penetration_motor_control`` + ``pen/serial_bus``
- RealSense D455F RGB-D: ``pyrealsense2`` with ``rs.align(rs.stream.color)``
"""

from __future__ import annotations

import logging
import math
import sys
import threading
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import numpy as np

from .geometry_utils import CameraIntrinsics

logger = logging.getLogger(__name__)

THIS_DIR = Path(__file__).resolve().parent
PROJECT_ROOT = THIS_DIR.parent
PEN_ROOT = PROJECT_ROOT / "pen"

def _ensure_driver_paths() -> None:
    """Expose root chassis modules and ``pen/`` drivers without ``penetrometer_control_v2``."""
    for p in (str(PROJECT_ROOT), str(PEN_ROOT)):
        if p not in sys.path:
            sys.path.insert(0, p)


_ensure_driver_paths()

from can_sdo_feedback import (  # noqa: E402
    DEFAULT_AXLE_SPACING_M,
    DEFAULT_GEAR_RATIO,
    DEFAULT_WHEEL_DIAMETER_M,
    DEFAULT_WHEEL_SPACING_M,
    FOUR_WHEEL_DRIVE_POLARITY as _FOUR_WHEEL_DRIVE_POLARITY,
    compute_sdo_chassis_velocity,
    resolve_chassis_velocity,
    validate_chassis_geometry,
)


class UpperLimitInterlockError(RuntimeError):
    """Raised when chassis motion is commanded while Z-axis is not safely at upper limit."""


@dataclass
class RGBDFrame:
    """Color-aligned RGB-D frame with camera intrinsics and timestamp."""

    color_bgr: np.ndarray
    depth_mm: np.ndarray
    intrinsics: CameraIntrinsics
    timestamp_s: float
    frame_number: int


@dataclass
class OdomPose:
    """2D differential-drive odometry state in fixed start/world frame {O}."""

    x_mm: float
    y_mm: float
    yaw_rad: float
    reverse_odom_mm: float
    vx_m_s: float
    wz_rad_s: float
    timestamp_s: float
    valid: bool
    sdo_positions: dict[str, int] = field(default_factory=dict)
    odom_source: str = "legacy_vx_mm_s"
    stale_wheels: tuple[str, ...] = ()


def quantize_chassis_cmd(
    vx_m_s: float,
    wz_rad_s: float,
    max_vx: float = 0.1,
    max_wz: float = 0.1,
) -> tuple[float, float]:
    """Clamp and quantize velocity commands to exact 0.001 increments required by protocol."""
    max_vx = min(0.1, abs(float(max_vx)))
    max_wz = min(0.1, abs(float(max_wz)))
    vx_clamped = max(-max_vx, min(max_vx, float(vx_m_s)))
    wz_clamped = max(-max_wz, min(max_wz, float(wz_rad_s)))
    return round(vx_clamped, 3), round(wz_clamped, 3)


def _best_effort_realsense_reset(rs: Any, serial_number: str) -> None:
    """Trigger best-effort USB hardware reset on the matching RealSense device."""
    try:
        ctx = rs.context()
        for dev in ctx.query_devices():
            if serial_number and dev.supports(rs.camera_info.serial_number):
                if dev.get_info(rs.camera_info.serial_number) != serial_number:
                    continue
            if hasattr(dev, "hardware_reset"):
                logger.warning("Triggering RealSense hardware_reset() before final retry.")
                dev.hardware_reset()
                return
    except Exception as exc:
        logger.debug("Best-effort RealSense hardware_reset skipped/failed: %s", exc)


class RealSenseRGBDCamera:
    """RealSense D455F RGB-D capture with Color-aligned Depth (`rs.align`) and 0x8007001f retry."""

    def __init__(
        self,
        width: int = 1280,
        height: int = 720,
        fps: int = 30,
        serial_number: str = "",
        warmup_frames: int = 10,
        *,
        max_start_attempts: int = 4,
        retry_delay_s: float = 0.5,
        fallback_profiles: tuple[tuple[int, int, int], ...] = (
            (1280, 720, 30),
            (848, 480, 30),
            (640, 480, 30),
        ),
        rs_module: Any | None = None,
    ) -> None:
        if rs_module is None:
            import pyrealsense2 as rs
        else:
            rs = rs_module

        self._rs = rs
        self.serial_number = str(serial_number or "").strip()
        self.warmup_frames = int(warmup_frames)
        max_attempts = max(1, int(max_start_attempts))
        delay_base = max(0.0, float(retry_delay_s))

        req_profile = (int(width), int(height), int(fps))
        profiles: list[tuple[int, int, int]] = []
        for prof in (req_profile, *fallback_profiles):
            tup = (int(prof[0]), int(prof[1]), int(prof[2]))
            if tup not in profiles:
                profiles.append(tup)

        self._pipeline = None
        self._profile = None
        self._align = None
        last_exc: Exception | None = None
        no_device = False

        for w, h, f in profiles:
            for attempt in range(1, max_attempts + 1):
                pipeline = rs.pipeline()
                cfg = rs.config()
                if self.serial_number:
                    cfg.enable_device(self.serial_number)
                cfg.enable_stream(rs.stream.color, w, h, rs.format.bgr8, f)
                cfg.enable_stream(rs.stream.depth, w, h, rs.format.z16, f)
                try:
                    profile = pipeline.start(cfg)
                    align = rs.align(rs.stream.color)
                    depth_sensor = profile.get_device().first_depth_sensor()
                    depth_scale_m = float(depth_sensor.get_depth_scale())
                    color_stream = profile.get_stream(rs.stream.color).as_video_stream_profile()
                    intr = color_stream.get_intrinsics()
                    intrinsics = CameraIntrinsics(
                        width=int(intr.width),
                        height=int(intr.height),
                        fx=float(intr.fx),
                        fy=float(intr.fy),
                        cx=float(intr.ppx),
                        cy=float(intr.ppy),
                        model=str(intr.model),
                        coeffs=tuple(float(c) for c in intr.coeffs[:5]),
                        depth_scale=depth_scale_m,
                    )
                    for _ in range(max(0, self.warmup_frames)):
                        pipeline.wait_for_frames(timeout_ms=5000)

                    self.width = w
                    self.height = h
                    self.fps = f
                    self._pipeline = pipeline
                    self._profile = profile
                    self._align = align
                    self.depth_scale_m = depth_scale_m
                    self.intrinsics = intrinsics
                    if (w, h, f) != req_profile or attempt > 1:
                        logger.info(
                            "RealSense D455F started at %dx%d@%d (attempt %d/%d).",
                            w,
                            h,
                            f,
                            attempt,
                            max_attempts,
                        )
                    return
                except Exception as exc:
                    last_exc = exc
                    try:
                        pipeline.stop()
                    except Exception:
                        pass
                    del pipeline
                    msg_low = str(exc).lower()
                    if "no device connected" in msg_low:
                        no_device = True
                        break
                    if "couldn't resolve requests" in msg_low:
                        logger.warning(
                            "Profile %dx%d@%d rejected by D455F (%s); trying next profile.",
                            w,
                            h,
                            f,
                            exc,
                        )
                        break
                    logger.warning(
                        "RealSense D455F start attempt %d/%d at %dx%d@%d failed: %s",
                        attempt,
                        max_attempts,
                        w,
                        h,
                        f,
                        exc,
                    )
                    if attempt == max_attempts - 1 and "0x8007001f" in msg_low:
                        _best_effort_realsense_reset(rs, self.serial_number)
                        time.sleep(2.5)
                    elif attempt < max_attempts:
                        time.sleep(delay_base * attempt)
            if no_device:
                break

        raise RuntimeError(
            f"RealSense D455F 启动失败（已重试 {max_attempts} 次）: {last_exc}。"
            "请确认 USB 3.0 线缆插紧且未被 fusion_control / RealSense Viewer 占用，必要时重新插拔相机。"
        ) from last_exc

    def read_aligned_frame(self, timeout_ms: int = 5000) -> RGBDFrame:
        last_exc: Exception | None = None
        for attempt in range(4):
            frames = self._pipeline.wait_for_frames(timeout_ms=timeout_ms)
            if not frames.get_color_frame() or not frames.get_depth_frame():
                last_exc = RuntimeError("RealSense frameset missing color or depth frame.")
                continue
            try:
                aligned = self._align.process(frames)
            except Exception as exc:
                last_exc = exc
                logger.warning("RealSense align.process attempt %d/4 failed: %s", attempt + 1, exc)
                self._align = self._rs.align(self._rs.stream.color)
                continue
            color_frame = aligned.get_color_frame()
            depth_frame = aligned.get_depth_frame()
            if not color_frame or not depth_frame:
                last_exc = RuntimeError("RealSense aligned RGB-D frame is incomplete.")
                continue

            color_bgr = np.asanyarray(color_frame.get_data()).copy()
            depth_raw = np.asanyarray(depth_frame.get_data())
            depth_mm = depth_raw.astype(np.float32) * float(self.depth_scale_m * 1000.0)
            return RGBDFrame(
                color_bgr=color_bgr,
                depth_mm=depth_mm,
                intrinsics=self.intrinsics,
                timestamp_s=time.monotonic(),
                frame_number=int(color_frame.get_frame_number()),
            )
        raise RuntimeError(f"RealSense aligned RGB-D capture failed after retries: {last_exc}")

    def close(self) -> None:
        if self._pipeline is not None:
            try:
                self._pipeline.stop()
            except Exception:
                pass
            self._pipeline = None


class ChassisBridge:
    """Thread-safe 115200 8N1 differential-drive chassis serial & odometry adapter."""

    def __init__(
        self,
        port: str,
        odometry_scale: float = 1.0,
        max_vx_m_s: float = 0.1,
        max_wz_rad_s: float = 0.1,
        wheel_diameter_m: float = DEFAULT_WHEEL_DIAMETER_M,
        gear_ratio: float = DEFAULT_GEAR_RATIO,
        wheel_spacing_m: float = DEFAULT_WHEEL_SPACING_M,
        axle_spacing_m: float = DEFAULT_AXLE_SPACING_M,
        use_sdo_velocity: bool = True,
    ) -> None:
        _ensure_driver_paths()
        import serial
        from chassis_control import ControlSession

        wheel_d, ratio, w_sp, a_sp = validate_chassis_geometry(
            wheel_diameter_m, gear_ratio, wheel_spacing_m, axle_spacing_m
        )

        self.port = str(port)
        self.odometry_scale = float(odometry_scale)
        self.max_vx_m_s = float(max_vx_m_s)
        self.max_wz_rad_s = float(max_wz_rad_s)
        self.wheel_diameter_m = wheel_d
        self.gear_ratio = ratio
        self.wheel_spacing_m = w_sp
        self.axle_spacing_m = a_sp
        self.use_sdo_velocity = bool(use_sdo_velocity)

        self._serial_cls = serial.Serial
        self.session = ControlSession(
            wheel_diameter_m=wheel_d,
            gear_ratio=ratio,
            wheel_spacing_m=w_sp,
            axle_spacing_m=a_sp,
            use_sdo_velocity=self.use_sdo_velocity,
        )
        self._lock = threading.RLock()
        self._stop_event = threading.Event()
        self._thread: threading.Thread | None = None
        self._opened_event = threading.Event()
        self._error: str = ""

        # Integrated 2D odometry in {O}
        self._x_mm = 0.0
        self._y_mm = 0.0
        self._yaw_rad = 0.0
        self._last_odom_t: float | None = None
        self._last_valid_frames = 0
        self._latest_vx = 0.0
        self._latest_wz = 0.0
        self._latest_valid_t: float | None = None
        self._sdo_positions: dict[str, int] = {}
        self._odom_source: str = "legacy_vx_mm_s"
        self._stale_wheels: tuple[str, ...] = ()

    def open(self, wait_timeout_s: float = 2.0) -> None:
        if self._thread is not None and self._thread.is_alive():
            return
        self._stop_event.clear()
        self._opened_event.clear()
        self._error = ""
        self._thread = threading.Thread(target=self._worker_loop, name="hand-eye-chassis", daemon=True)
        self._thread.start()
        if not self._opened_event.wait(timeout=wait_timeout_s):
            self.close()
            raise TimeoutError(f"Timed out opening chassis serial port {self.port}: {self._error}")
        if self._error:
            self.close()
            raise RuntimeError(self._error)

    def wait_for_telemetry(self, timeout_s: float = 1.5) -> bool:
        """Poll until fresh chassis telemetry arrives (avoid frame-0 stale odom)."""
        deadline = time.monotonic() + max(0.0, float(timeout_s))
        while True:
            if self.get_odom_pose(stale_timeout_s=0.5).valid:
                return True
            if time.monotonic() >= deadline:
                return False
            time.sleep(0.02)

    def _worker_loop(self) -> None:
        link = None
        try:
            link = self._serial_cls(port=None, baudrate=115200, timeout=0, write_timeout=0.05)
            link.dtr = False
            link.rts = False
            link.port = self.port
            link.open()
            self.session.set_enabled(True)
            self._opened_event.set()

            while not self._stop_event.is_set():
                self.session.tick(link)
                waiting = link.in_waiting
                if waiting:
                    data = link.read(min(waiting, 4096))
                    if data:
                        self.session.receive(data)
                        self._update_odometry_from_session()
                with self.session.lock:
                    closing_done = self.session.closing and not self.session.pending_stop
                if closing_done:
                    break
                time.sleep(0.005)
        except Exception as exc:
            self._error = f"Chassis serial error on {self.port}: {exc}"
            self._opened_event.set()
            if link is not None and link.is_open:
                self.session.best_effort_stop(link)
        finally:
            self.session.enabled = False
            if link is not None:
                try:
                    link.close()
                except Exception:
                    pass

    def _compute_sdo_chassis_velocity(
        self, motor_monitoring: dict[str, Any] | None
    ) -> tuple[float, float] | None:
        """Compute high-resolution (vx_m_s, wz_rad_s) from 4-wheel SDO VELOCITY (0.1 rpm)."""
        if not self.use_sdo_velocity:
            return None
        return compute_sdo_chassis_velocity(
            motor_monitoring,
            wheel_diameter_m=self.wheel_diameter_m,
            gear_ratio=self.gear_ratio,
            wheel_spacing_m=self.wheel_spacing_m,
            axle_spacing_m=self.axle_spacing_m,
        )

    def _update_odometry_from_session(self) -> None:
        snap = self.session.snapshot()
        now = time.monotonic()
        telem = snap.get("telemetry")
        valid_frames = int(snap.get("valid_frames", 0))
        motor_monitoring = snap.get("motor_monitoring")

        sdo_pos: dict[str, int] = {}
        for name, row in (motor_monitoring or {}).items():
            pos_field = (row.get("fields") or {}).get("POSITION")
            if pos_field and pos_field.get("valid") and pos_field.get("value") is not None:
                sdo_pos[name] = int(pos_field["value"])

        with self._lock:
            if sdo_pos:
                self._sdo_positions = sdo_pos
            if telem is not None and valid_frames > self._last_valid_frames:
                self._last_valid_frames = valid_frames
                resolved = resolve_chassis_velocity(
                    telem,
                    motor_monitoring,
                    wheel_diameter_m=self.wheel_diameter_m,
                    gear_ratio=self.gear_ratio,
                    wheel_spacing_m=self.wheel_spacing_m,
                    axle_spacing_m=self.axle_spacing_m,
                    use_sdo_velocity=self.use_sdo_velocity,
                )
                if resolved is not None:
                    vx = float(resolved["vx_m_s"])
                    wz = float(resolved["wz_rad_s"])
                    odom_source = str(resolved["source"])
                    stale_wheels = tuple(resolved.get("stale_wheels") or ())
                else:
                    vx = float(telem["vx_m_s"])
                    wz = float(telem["wz_rad_s"])
                    odom_source = "legacy_vx_mm_s"
                    stale_wheels = ()
                if self._last_odom_t is not None:
                    dt = min(max(0.0, now - self._last_odom_t), 0.25)
                    v_mm_s = vx * 1000.0 * self.odometry_scale
                    yaw_mid = self._yaw_rad + 0.5 * wz * dt
                    self._x_mm += v_mm_s * math.cos(yaw_mid) * dt
                    self._y_mm += v_mm_s * math.sin(yaw_mid) * dt
                    self._yaw_rad += wz * dt
                self._last_odom_t = now
                self._latest_valid_t = now
                self._latest_vx = vx
                self._latest_wz = wz
                self._odom_source = odom_source
                self._stale_wheels = stale_wheels

    def zero_odom(self) -> None:
        with self._lock:
            self._x_mm = 0.0
            self._y_mm = 0.0
            self._yaw_rad = 0.0
            self._last_odom_t = time.monotonic()

    def get_odom_pose(self, stale_timeout_s: float = 0.5) -> OdomPose:
        now = time.monotonic()
        with self._lock:
            fresh = self._latest_valid_t is not None and (now - self._latest_valid_t) <= stale_timeout_s
            return OdomPose(
                x_mm=self._x_mm,
                y_mm=self._y_mm,
                yaw_rad=self._yaw_rad,
                reverse_odom_mm=-self._x_mm,
                vx_m_s=self._latest_vx,
                wz_rad_s=self._latest_wz,
                timestamp_s=self._latest_valid_t or now,
                valid=fresh,
                sdo_positions=dict(self._sdo_positions),
                odom_source=self._odom_source,
                stale_wheels=self._stale_wheels,
            )

    def send_velocity(self, vx_m_s: float, wz_rad_s: float, duration: float = 0.6) -> tuple[float, float]:
        vx_q, wz_q = quantize_chassis_cmd(vx_m_s, wz_rad_s, self.max_vx_m_s, self.max_wz_rad_s)
        if vx_q == 0.0 and wz_q == 0.0:
            self.stop()
            return 0.0, 0.0
        eff_dur = min(9.5, max(0.2, float(duration)))
        renew_thresh = min(1.0, 0.5 * eff_dur)
        with self.session.lock:
            self.session.heartbeat()
            now = self.session.clock()
            remaining = float(self.session.deadline - now)
            if self.session.target == (0.0, 0.0) or remaining <= renew_thresh:
                self.session.start(vx_q, wz_q, eff_dur)
            else:
                self.session.update_target(vx_q, wz_q, duration=eff_dur)
                self.session.heartbeat()
        return vx_q, wz_q

    def stop(self) -> None:
        self.session.stop("hand_eye stop")

    def close(self) -> None:
        self.session.shutdown()
        if self._thread is not None and self._thread.is_alive():
            self._thread.join(timeout=2.0)
        self._stop_event.set()
        if self._thread is not None and self._thread.is_alive():
            self._thread.join(timeout=1.0)


class MockChassisBridge:
    """Deterministic kinematics simulator matching `ChassisBridge` API."""

    def __init__(
        self,
        initial_x_mm: float = 0.0,
        initial_y_mm: float = 0.0,
        initial_yaw_rad: float = 0.0,
        true_odom_scale: float = 1.0,
        reported_odom_scale: float = 1.0,
        max_vx_m_s: float = 0.1,
        max_wz_rad_s: float = 0.1,
        yaw_drift_bias_rad_s: float = 0.0,
    ) -> None:
        self._lock = threading.RLock()
        self.true_x_mm = float(initial_x_mm)
        self.true_y_mm = float(initial_y_mm)
        self.true_yaw_rad = float(initial_yaw_rad)
        self.odom_x_mm = 0.0
        self.odom_y_mm = 0.0
        self.odom_yaw_rad = 0.0
        self.true_odom_scale = float(true_odom_scale)
        self.reported_odom_scale = float(reported_odom_scale)
        self.max_vx_m_s = float(max_vx_m_s)
        self.max_wz_rad_s = float(max_wz_rad_s)
        self.yaw_drift_bias_rad_s = float(yaw_drift_bias_rad_s)
        self.cmd_vx = 0.0
        self.cmd_wz = 0.0
        self.command_history: list[tuple[float, float]] = []
        self.stop_calls = 0
        self._odom_valid = True
        self._last_step_t = time.monotonic()

    def open(self, wait_timeout_s: float = 2.0) -> None:
        self._last_step_t = time.monotonic()

    def set_odom_valid(self, valid: bool) -> None:
        with self._lock:
            self._odom_valid = bool(valid)

    def zero_odom(self) -> None:
        with self._lock:
            self.odom_x_mm = 0.0
            self.odom_y_mm = 0.0
            self.odom_yaw_rad = 0.0

    def step(self, dt_s: float) -> None:
        with self._lock:
            dt = max(0.0, float(dt_s))
            drift_wz = self.yaw_drift_bias_rad_s if abs(self.cmd_vx) > 1e-6 else 0.0
            eff_true_wz = self.cmd_wz + drift_wz
            v_true_mm_s = self.cmd_vx * 1000.0 * self.true_odom_scale
            yaw_mid_true = self.true_yaw_rad + 0.5 * eff_true_wz * dt
            self.true_x_mm += v_true_mm_s * math.cos(yaw_mid_true) * dt
            self.true_y_mm += v_true_mm_s * math.sin(yaw_mid_true) * dt
            self.true_yaw_rad += eff_true_wz * dt

            v_odom_mm_s = self.cmd_vx * 1000.0 * self.reported_odom_scale
            yaw_mid_odom = self.odom_yaw_rad + 0.5 * self.cmd_wz * dt
            self.odom_x_mm += v_odom_mm_s * math.cos(yaw_mid_odom) * dt
            self.odom_y_mm += v_odom_mm_s * math.sin(yaw_mid_odom) * dt
            self.odom_yaw_rad += self.cmd_wz * dt

    def get_true_pose(self) -> tuple[float, float, float]:
        with self._lock:
            return self.true_x_mm, self.true_y_mm, self.true_yaw_rad

    def get_true_wz(self) -> float:
        with self._lock:
            drift_wz = self.yaw_drift_bias_rad_s if abs(self.cmd_vx) > 1e-6 else 0.0
            return float(self.cmd_wz + drift_wz)

    def get_odom_pose(self, stale_timeout_s: float = 0.5) -> OdomPose:
        with self._lock:
            return OdomPose(
                x_mm=self.odom_x_mm,
                y_mm=self.odom_y_mm,
                yaw_rad=self.odom_yaw_rad,
                reverse_odom_mm=-self.odom_x_mm,
                vx_m_s=self.cmd_vx,
                wz_rad_s=self.cmd_wz,
                timestamp_s=time.monotonic(),
                valid=self._odom_valid,
                odom_source="mock",
            )

    def send_velocity(self, vx_m_s: float, wz_rad_s: float, duration: float = 0.6) -> tuple[float, float]:
        vx_q, wz_q = quantize_chassis_cmd(vx_m_s, wz_rad_s, self.max_vx_m_s, self.max_wz_rad_s)
        with self._lock:
            self.cmd_vx = vx_q
            self.cmd_wz = wz_q
            self.command_history.append((vx_q, wz_q))
        return vx_q, wz_q

    def stop(self) -> None:
        with self._lock:
            self.cmd_vx = 0.0
            self.cmd_wz = 0.0
            self.stop_calls += 1
            self.command_history.append((0.0, 0.0))

    def close(self) -> None:
        self.stop()


class RS485ZAxisAdapter:
    """RS-485 Slave 1 Z-axis penetration motor wrapper reusing `pen/` drivers."""

    def __init__(
        self,
        port: str,
        slave_address: int = 1,
        parity: str = "auto",
        upper_limit_register: int = 0x0009,
        upper_limit_bit_mask: int = 0x0001,
        upper_limit_active_high: bool = True,
    ) -> None:
        _ensure_driver_paths()
        import serial
        from penetration_motor_control import PenetrationMotorCommunication, PenetrationMotorController
        from serial_bus import SharedSerialBus

        self.port = str(port)
        self.slave_address = int(slave_address)
        self.parity_pref = str(parity).upper()
        self.upper_limit_register = int(upper_limit_register)
        self.upper_limit_bit_mask = int(upper_limit_bit_mask)
        self.upper_limit_active_high = bool(upper_limit_active_high)

        self._serial_mod = serial
        self._bus = SharedSerialBus
        self._comm_cls = PenetrationMotorCommunication
        self._ctrl_cls = PenetrationMotorController
        self.comm = None
        self.ctrl = None
        self._ser = None
        self._lock = None
        self._z_moving = False

    def open(self) -> str:
        parity_candidates = (
            [self._serial_mod.PARITY_EVEN, self._serial_mod.PARITY_NONE]
            if self.parity_pref == "AUTO"
            else [
                self._serial_mod.PARITY_NONE
                if self.parity_pref == "N"
                else self._serial_mod.PARITY_EVEN
            ]
        )
        ser, lock = self._bus.open_port(self.port, baudrate=19200, parity=parity_candidates[0])
        comm = self._comm_cls(ser, slave_address=self.slave_address, bus_lock=lock)
        chosen_parity = parity_candidates[0]
        if len(parity_candidates) > 1:
            connected = False
            for par in parity_candidates:
                with lock:
                    ser.parity = par
                    ser.reset_input_buffer()
                    ser.reset_output_buffer()
                    time.sleep(0.005)
                try:
                    comm.test_connection()
                    chosen_parity = par
                    connected = True
                    break
                except Exception:
                    continue
            if not connected:
                logger.warning("Auto-parity probe on %s did not receive response; keeping %s.", self.port, chosen_parity)

        self._ser = ser
        self._lock = lock
        self.comm = comm
        self.ctrl = self._ctrl_cls(comm)
        if hasattr(self.ctrl, "sync_from_hardware"):
            self.ctrl.sync_from_hardware()
        return f"RS485 Z-axis {self.port} (19200 8{chosen_parity}1, slave={self.slave_address})"

    @property
    def z_moving(self) -> bool:
        return bool(self._z_moving)

    def get_position_mm(self) -> float:
        if self.ctrl is None:
            raise RuntimeError("RS485 Z-axis adapter is not open.")
        return float(self.ctrl.get_position_mm())

    def read_upper_limit_switch(self) -> bool:
        if self.comm is None:
            raise RuntimeError("RS485 Z-axis adapter is not open.")
        raw_val = int(self.comm.read_register(self.upper_limit_register, functioncode=3))
        bit_set = bool(raw_val & self.upper_limit_bit_mask)
        return bit_set if self.upper_limit_active_high else (not bit_set)

    def move_distance_down(self, speed_mm_s: float, distance_mm: float) -> None:
        if self.ctrl is None:
            raise RuntimeError("RS485 Z-axis adapter is not open.")
        self._z_moving = True
        self.ctrl.move_distance_down(float(speed_mm_s), float(distance_mm))

    def move_distance_up(self, speed_mm_s: float, distance_mm: float) -> None:
        if self.ctrl is None:
            raise RuntimeError("RS485 Z-axis adapter is not open.")
        self._z_moving = True
        self.ctrl.move_distance_up(float(speed_mm_s), float(distance_mm))

    def return_to_top(self, speed_mm_s: float = 2.0) -> int:
        if self.ctrl is None:
            raise RuntimeError("RS485 Z-axis adapter is not open.")
        self._z_moving = True
        delta = int(self.ctrl.return_to_encoder_zero(float(speed_mm_s)))
        if delta == 0:
            self._z_moving = False
        return delta

    def stop(self) -> None:
        if self.ctrl is not None:
            self.ctrl.stop_motor(0)
        self._z_moving = False

    def emergency_stop(self) -> None:
        if self.ctrl is not None:
            try:
                self.ctrl.stop_motor(1)
            except Exception as exc:
                logger.error("Failed Z-axis emergency stop: %s", exc)
        self._z_moving = False

    def close(self) -> None:
        try:
            self.stop()
        except Exception:
            pass
        self._bus.close_port(self.port)
        self.comm = None
        self.ctrl = None


class MockZAxisAdapter:
    """Offline Z-axis penetrometer simulator with hardware upper-limit switch & stage trace."""

    def __init__(
        self,
        initial_z_mm: float = 0.0,
        hw_switch_tol_mm: float = 0.25,
        fail_comm: bool = False,
    ) -> None:
        self._lock = threading.RLock()
        self.z_mm = float(initial_z_mm)
        self.target_z_mm = float(initial_z_mm)
        self.speed_mm_s = 0.0
        self.hw_switch_tol_mm = float(hw_switch_tol_mm)
        self.fail_comm = bool(fail_comm)
        self.z_moving = False
        self.emergency_stopped = False
        self.motion_log: list[dict[str, Any]] = []
        self._force_hw_switch: bool | None = None

    def open(self) -> str:
        return "Mock RS485 Z-axis"

    def set_forced_hw_switch(self, active: bool | None) -> None:
        with self._lock:
            self._force_hw_switch = active

    def get_position_mm(self) -> float:
        with self._lock:
            if self.fail_comm:
                raise IOError("Simulated Modbus read timeout")
            return self.z_mm

    def read_upper_limit_switch(self) -> bool:
        with self._lock:
            if self.fail_comm:
                raise IOError("Simulated Modbus DI read timeout")
            if self._force_hw_switch is not None:
                return bool(self._force_hw_switch)
            return self.z_mm <= self.hw_switch_tol_mm and not self.z_moving

    def move_distance_down(self, speed_mm_s: float, distance_mm: float) -> None:
        with self._lock:
            self.speed_mm_s = abs(float(speed_mm_s))
            self.target_z_mm = self.z_mm + abs(float(distance_mm))
            self.z_moving = True
            self.motion_log.append(
                {
                    "cmd": "down",
                    "speed_mm_s": self.speed_mm_s,
                    "start_z_mm": self.z_mm,
                    "target_z_mm": self.target_z_mm,
                }
            )

    def move_distance_up(self, speed_mm_s: float, distance_mm: float) -> None:
        with self._lock:
            self.speed_mm_s = abs(float(speed_mm_s))
            self.target_z_mm = max(0.0, self.z_mm - abs(float(distance_mm)))
            self.z_moving = True
            self.motion_log.append(
                {
                    "cmd": "up",
                    "speed_mm_s": self.speed_mm_s,
                    "start_z_mm": self.z_mm,
                    "target_z_mm": self.target_z_mm,
                }
            )

    def return_to_top(self, speed_mm_s: float = 2.0) -> int:
        with self._lock:
            dist = self.z_mm
            self.speed_mm_s = abs(float(speed_mm_s))
            self.target_z_mm = 0.0
            self.z_moving = abs(dist) > 1e-6
            self.motion_log.append(
                {
                    "cmd": "return_to_top",
                    "speed_mm_s": self.speed_mm_s,
                    "start_z_mm": self.z_mm,
                    "target_z_mm": 0.0,
                }
            )
            return int(round(-dist * 50000.0))

    def step(self, dt_s: float) -> None:
        with self._lock:
            if not self.z_moving:
                return
            delta = self.speed_mm_s * max(0.0, float(dt_s))
            diff = self.target_z_mm - self.z_mm
            if abs(diff) <= delta:
                self.z_mm = self.target_z_mm
                self.z_moving = False
            else:
                self.z_mm += math.copysign(delta, diff)

    def stop(self) -> None:
        with self._lock:
            self.z_moving = False

    def emergency_stop(self) -> None:
        with self._lock:
            self.z_moving = False
            self.emergency_stopped = True

    def close(self) -> None:
        self.stop()

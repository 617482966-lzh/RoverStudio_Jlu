# -*- coding: utf-8 -*-
"""D455F built-in 6-axis IMU closed-loop heading-hold (anti-drift) adapter & controller.

Reuses ``fusion_control.d455f_imu`` (``RealSenseMotionBackend`` and
``compute_d455f_attitude_deg``) strictly read-only without rewriting any
RealSense SDK or serial driver code.

Physics for Mount A oblique camera installations (without needing prior T_C2V):
- Stationary D455F accelerometer measures upward support reaction ``+Z_V`` in ``{C}``:
  ``u_C = mean(accel_c) / ||mean(accel_c)||``.
- Stationary gyroscope mean gives 3-axis zero bias ``b_g = mean(gyro_c)``.
- Vehicle yaw rate around vertical axis ``+Z_V`` during motion is the scalar projection:
  ``wz_V = yaw_sign * ((gyro_c - b_g) . u_C)``.
"""

from __future__ import annotations

from dataclasses import dataclass
import logging
import math
from pathlib import Path
import sys
import threading
import time
from typing import Any, Callable

import numpy as np

PROJECT_ROOT = Path(__file__).resolve().parent.parent
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from fusion_control.d455f_imu import RealSenseMotionBackend, compute_d455f_attitude_deg

logger = logging.getLogger(__name__)


def wrap_angle_rad(angle_rad: float) -> float:
    """Wrap an angle in radians to ``(-pi, pi]``."""
    a = float(angle_rad)
    return float((a + math.pi) % (2.0 * math.pi) - math.pi)


def _normalize_sign(sign: float) -> float:
    s = float(sign)
    if abs(s) < 1e-9 or not math.isfinite(s):
        raise ValueError(f"yaw_sign must be non-zero (+1 or -1), got {sign!r}")
    return 1.0 if s > 0.0 else -1.0


def compute_gravity_up_unit_vector(accel_samples: np.ndarray) -> np.ndarray:
    """Compute unit upward normal vector ``u_C = +Z_V`` in ``{C}`` from stationary accel samples."""
    arr = np.asarray(accel_samples, dtype=np.float64).reshape(-1, 3)
    if arr.shape[0] == 0 or not np.all(np.isfinite(arr)):
        raise ValueError("accel_samples must be non-empty and finite.")
    g_mean = np.mean(arr, axis=0)
    norm = float(np.linalg.norm(g_mean))
    if not (5.0 <= norm <= 15.0):
        raise ValueError(
            f"Stationary gravity magnitude out of expected range [5, 15] m/s^2: {norm:.3f}"
        )
    return (g_mean / norm).astype(np.float64)


def project_gyro_to_vehicle_yaw_rate(
    gyro_c: np.ndarray,
    gyro_bias_c: np.ndarray,
    up_unit_c: np.ndarray,
    yaw_sign: float = 1.0,
) -> float:
    """Project bias-corrected camera gyro vector ``gyro_c`` onto vehicle vertical ``up_unit_c``."""
    g = np.asarray(gyro_c, dtype=np.float64).reshape(3)
    b = np.asarray(gyro_bias_c, dtype=np.float64).reshape(3)
    u = np.asarray(up_unit_c, dtype=np.float64).reshape(3)
    sign = _normalize_sign(yaw_sign)
    return float(sign * np.dot(g - b, u))


@dataclass
class ImuHeadingConfig:
    """Configuration for D455F IMU zero-bias calibration and heading-hold PI+D loop."""

    enabled: bool = True
    bias_calib_s: float = 0.6
    kp_yaw: float = 1.2
    ki_yaw: float = 0.25
    kd_yaw: float = 0.08
    max_integral_wz_rad_s: float = 0.035
    deadband_deg: float = 0.15
    max_wz_rad_s: float = 0.05
    yaw_sign: float = 1.0
    stale_timeout_s: float = 0.4
    max_error_fallback_deg: float = 12.0

    def __post_init__(self) -> None:
        self.enabled = bool(self.enabled)
        self.bias_calib_s = max(0.02, float(self.bias_calib_s))
        self.kp_yaw = max(0.0, float(self.kp_yaw))
        self.ki_yaw = max(0.0, float(self.ki_yaw))
        self.kd_yaw = max(0.0, float(self.kd_yaw))
        self.max_integral_wz_rad_s = max(0.0, float(self.max_integral_wz_rad_s))
        self.deadband_deg = max(0.0, float(self.deadband_deg))
        self.max_wz_rad_s = min(0.1, max(0.0, float(self.max_wz_rad_s)))
        self.yaw_sign = _normalize_sign(self.yaw_sign)
        self.stale_timeout_s = max(0.05, float(self.stale_timeout_s))
        self.max_error_fallback_deg = max(1.0, float(self.max_error_fallback_deg))


@dataclass(frozen=True)
class ImuHeadingState:
    """Snapshot of D455F IMU integrated relative heading, yaw rate, and health."""

    yaw_rad: float
    yaw_deg: float
    wz_rad_s: float
    pitch_deg: float
    roll_deg: float
    calibrated: bool
    fresh: bool
    valid: bool
    sample_count: int
    device_desc: str
    detail: str
    timestamp_s: float


class HeadingHoldController:
    """Stateful PI+D closed-loop heading keeper with anti-windup and runaway guard."""

    def __init__(self, cfg: ImuHeadingConfig | None = None) -> None:
        self.cfg = cfg or ImuHeadingConfig()
        self.target_yaw_rad = 0.0
        self._integral_rad_s = 0.0
        self._fallback_triggered = False

    def reset(self, target_yaw_rad: float = 0.0) -> None:
        self.target_yaw_rad = float(target_yaw_rad)
        self._integral_rad_s = 0.0
        self._fallback_triggered = False

    def compute_wz_rad_s(
        self,
        imu_state: ImuHeadingState | None,
        dt_s: float,
    ) -> tuple[float, dict[str, Any]]:
        if not self.cfg.enabled:
            return 0.0, {"active": False, "reason": "disabled", "yaw_err_deg": 0.0}

        if imu_state is None or not (
            imu_state.valid and imu_state.fresh and imu_state.calibrated
        ):
            self._integral_rad_s = 0.0
            reason = imu_state.detail if imu_state is not None else "imu_missing"
            return 0.0, {
                "active": False,
                "reason": f"imu_unavailable:{reason}",
                "yaw_err_deg": 0.0,
            }

        yaw_err_rad = wrap_angle_rad(self.target_yaw_rad - float(imu_state.yaw_rad))
        yaw_err_deg = math.degrees(yaw_err_rad)

        if self._fallback_triggered:
            return 0.0, {
                "active": False,
                "reason": "fallback_latched",
                "yaw_err_deg": yaw_err_deg,
            }

        if abs(yaw_err_deg) > self.cfg.max_error_fallback_deg:
            self._fallback_triggered = True
            self._integral_rad_s = 0.0
            return 0.0, {
                "active": False,
                "reason": f"yaw_err_exceeded_{self.cfg.max_error_fallback_deg:.1f}deg",
                "yaw_err_deg": yaw_err_deg,
            }

        dt = max(0.0, min(float(dt_s), 0.25))
        if abs(yaw_err_deg) <= self.cfg.deadband_deg:
            # Keep accumulated bias compensation while avoiding chatter inside deadband.
            p_term = 0.0
        else:
            p_term = self.cfg.kp_yaw * yaw_err_rad
            if self.cfg.ki_yaw > 0.0 and self.cfg.max_integral_wz_rad_s > 0.0:
                max_i = self.cfg.max_integral_wz_rad_s / self.cfg.ki_yaw
                self._integral_rad_s = max(
                    -max_i, min(max_i, self._integral_rad_s + yaw_err_rad * dt)
                )

        i_term = self.cfg.ki_yaw * self._integral_rad_s
        d_term = -self.cfg.kd_yaw * float(imu_state.wz_rad_s)
        raw_wz = p_term + i_term + d_term
        wz_cmd = max(-self.cfg.max_wz_rad_s, min(self.cfg.max_wz_rad_s, raw_wz))
        return float(wz_cmd), {
            "active": True,
            "reason": "ok",
            "yaw_err_deg": yaw_err_deg,
            "p_term": p_term,
            "i_term": i_term,
            "d_term": d_term,
        }


class D455fImuHeadingAdapter:
    """Thread-safe heading integrator reusing ``fusion_control.d455f_imu.RealSenseMotionBackend``."""

    def __init__(
        self,
        serial: str = "",
        cfg: ImuHeadingConfig | None = None,
        *,
        backend_factory: Callable[[], Any] | None = None,
        poll_sleep_s: float = 0.008,
        max_open_attempts: int = 3,
        retry_delay_s: float = 0.4,
    ) -> None:
        self.serial = str(serial or "").strip()
        self.cfg = cfg or ImuHeadingConfig()
        self._backend_factory = backend_factory or (
            lambda: RealSenseMotionBackend(max_open_attempts=1)
        )
        self._poll_sleep_s = max(0.001, float(poll_sleep_s))
        self._max_open_attempts = max(1, int(max_open_attempts))
        self._retry_delay_s = max(0.0, float(retry_delay_s))

        self._lock = threading.RLock()
        self._stop_event = threading.Event()
        self._calib_done_event = threading.Event()
        self._thread: threading.Thread | None = None
        self._backend: Any = None

        self._device_desc = ""
        self._yaw_sign = _normalize_sign(self.cfg.yaw_sign)
        self._calibrated = False
        self._calib_active = False
        self._calib_duration_s = float(self.cfg.bias_calib_s)
        self._calib_start_t = 0.0
        self._calib_accels: list[tuple[float, float, float]] = []
        self._calib_gyros: list[tuple[float, float, float]] = []

        self._up_unit_c = np.array([0.0, -1.0, 0.0], dtype=np.float64)
        self._gyro_bias_c = np.zeros(3, dtype=np.float64)
        self._gravity_ema: tuple[float, float, float] | None = None
        self._pitch_deg = 0.0
        self._roll_deg = 0.0

        self._yaw_rad = 0.0
        self._wz_rad_s = 0.0
        self._sample_count = 0
        self._last_sample_t: float | None = None
        self._last_gyro_integ_t: float | None = None
        self._detail = "not_started"
        self._stopped = True

    def open(self) -> str:
        with self._lock:
            if self._thread is not None and self._thread.is_alive():
                return self._device_desc
            last_exc: Exception | None = None
            backend: Any = None
            desc = ""
            for attempt in range(1, self._max_open_attempts + 1):
                cand = self._backend_factory()
                try:
                    desc = str(cand.open(self.serial))
                    backend = cand
                    break
                except Exception as exc:
                    last_exc = exc
                    try:
                        cand.close()
                    except Exception:
                        pass
                    if attempt < self._max_open_attempts:
                        logger.warning(
                            "D455F IMU open attempt %d/%d failed: %s; retrying.",
                            attempt,
                            self._max_open_attempts,
                            exc,
                        )
                        time.sleep(self._retry_delay_s * attempt)
            if backend is None:
                assert last_exc is not None
                raise last_exc
            self._backend = backend
            self._device_desc = desc
            self._stop_event.clear()
            self._stopped = False
            self._calibrated = False
            self._last_sample_t = None
            self._last_gyro_integ_t = None
            self._sample_count = 0
            self._gravity_ema = None
            self._start_calibration_locked(self.cfg.bias_calib_s)

            t = threading.Thread(
                target=self._poll_loop,
                name="d455f-imu-heading",
                daemon=True,
            )
            self._thread = t
            t.start()
            return desc

    def _start_calibration_locked(self, duration_s: float) -> None:
        self._calib_done_event.clear()
        self._calib_active = True
        self._calib_duration_s = max(0.02, float(duration_s))
        self._calib_start_t = time.monotonic()
        self._calib_accels.clear()
        self._calib_gyros.clear()
        self._calibrated = False
        self._yaw_rad = 0.0
        self._wz_rad_s = 0.0
        self._last_gyro_integ_t = None
        self._detail = "calibrating"

    def set_yaw_sign(self, sign: float) -> None:
        norm = _normalize_sign(sign)
        with self._lock:
            if abs(norm - self._yaw_sign) > 0.5:
                self._yaw_rad = -self._yaw_rad
                self._wz_rad_s = -self._wz_rad_s
            self._yaw_sign = norm
            self.cfg.yaw_sign = norm

    def zero_heading(self) -> None:
        with self._lock:
            self._yaw_rad = 0.0

    def wait_until_calibrated(
        self,
        timeout_s: float = 2.0,
        abort_check: Callable[[], bool] | None = None,
    ) -> bool:
        deadline = time.monotonic() + max(0.0, float(timeout_s))
        while time.monotonic() < deadline:
            if abort_check is not None and abort_check():
                return False
            if self._calib_done_event.wait(timeout=0.05):
                return True
        return self._calib_done_event.is_set()

    def calibrate_stationary(
        self,
        duration_s: float | None = None,
        timeout_s: float = 3.0,
        abort_check: Callable[[], bool] | None = None,
    ) -> ImuHeadingState:
        dur = float(duration_s) if duration_s is not None else float(self.cfg.bias_calib_s)
        with self._lock:
            if self._stopped or self._backend is None:
                raise RuntimeError("D455F IMU adapter is not open.")
            self._start_calibration_locked(dur)

        wait_budget = max(float(timeout_s), dur + 1.0)
        if not self.wait_until_calibrated(timeout_s=wait_budget, abort_check=abort_check):
            st = self.get_state()
            raise TimeoutError(
                f"IMU stationary zero-bias calibration did not finish within {wait_budget:.1f}s "
                f"(detail={st.detail})."
            )
        return self.get_state()

    def _poll_loop(self) -> None:
        try:
            while not self._stop_event.is_set():
                backend = self._backend
                if backend is None:
                    break
                samples = backend.poll_samples(64)
                now = time.monotonic()
                if samples:
                    gyro_batch: list[tuple[float, float, float]] = []
                    with self._lock:
                        self._last_sample_t = now
                        self._sample_count += len(samples)
                        for kind, x, y, z in samples:
                            vec = (float(x), float(y), float(z))
                            if kind == "accel":
                                if self._gravity_ema is None:
                                    self._gravity_ema = vec
                                else:
                                    a = 0.25
                                    self._gravity_ema = (
                                        (1.0 - a) * self._gravity_ema[0] + a * vec[0],
                                        (1.0 - a) * self._gravity_ema[1] + a * vec[1],
                                        (1.0 - a) * self._gravity_ema[2] + a * vec[2],
                                    )
                                self._pitch_deg, self._roll_deg = compute_d455f_attitude_deg(
                                    *self._gravity_ema
                                )
                                if self._calib_active:
                                    self._calib_accels.append(vec)
                            elif kind == "gyro":
                                gyro_batch.append(vec)
                                if self._calib_active:
                                    self._calib_gyros.append(vec)

                        if self._calib_active:
                            elapsed_c = now - self._calib_start_t
                            if (
                                elapsed_c >= self._calib_duration_s
                                and len(self._calib_accels) >= 3
                                and len(self._calib_gyros) >= 3
                            ):
                                try:
                                    up_u = compute_gravity_up_unit_vector(
                                        np.asarray(self._calib_accels, dtype=np.float64)
                                    )
                                    g_arr = np.asarray(self._calib_gyros, dtype=np.float64)
                                    g_mean = np.mean(g_arr, axis=0)
                                    g_std = np.std(g_arr, axis=0)
                                    if (
                                        float(np.linalg.norm(g_mean)) < 0.5
                                        and float(np.max(g_std)) < 0.25
                                    ):
                                        self._up_unit_c = up_u
                                        self._gyro_bias_c = g_mean
                                        self._yaw_rad = 0.0
                                        self._wz_rad_s = 0.0
                                        self._calibrated = True
                                        self._calib_active = False
                                        self._last_gyro_integ_t = now
                                        self._detail = "ready"
                                        self._calib_done_event.set()
                                    else:
                                        self._calib_start_t = now
                                        self._calib_accels.clear()
                                        self._calib_gyros.clear()
                                        self._detail = "motion_detected_retrying"
                                except Exception:
                                    self._calib_start_t = now
                                    self._calib_accels.clear()
                                    self._calib_gyros.clear()
                                    self._detail = "accel_invalid_retrying"
                        elif self._calibrated and gyro_batch:
                            g_bar = np.mean(np.asarray(gyro_batch, dtype=np.float64), axis=0)
                            wz_v = project_gyro_to_vehicle_yaw_rate(
                                g_bar,
                                self._gyro_bias_c,
                                self._up_unit_c,
                                self._yaw_sign,
                            )
                            self._wz_rad_s = wz_v
                            if self._last_gyro_integ_t is not None:
                                dt = min(max(0.0, now - self._last_gyro_integ_t), 0.15)
                                self._yaw_rad += wz_v * dt
                            self._last_gyro_integ_t = now
                            self._detail = "ready"
                self._stop_event.wait(self._poll_sleep_s)
        except Exception as exc:
            logger.warning("D455F IMU poll thread stopped on error: %s", exc)
            with self._lock:
                self._detail = f"poll_error:{exc}"
        finally:
            with self._lock:
                self._stopped = True

    def get_state(self) -> ImuHeadingState:
        now = time.monotonic()
        with self._lock:
            fresh = (
                self._last_sample_t is not None
                and (now - self._last_sample_t) <= self.cfg.stale_timeout_s
                and not self._stopped
            )
            valid = bool(fresh and self._calibrated)
            detail = self._detail
            if not self._stopped and self._last_sample_t is not None and not fresh:
                detail = "stale_timeout"
            return ImuHeadingState(
                yaw_rad=float(self._yaw_rad),
                yaw_deg=float(math.degrees(self._yaw_rad)),
                wz_rad_s=float(self._wz_rad_s),
                pitch_deg=float(self._pitch_deg),
                roll_deg=float(self._roll_deg),
                calibrated=bool(self._calibrated),
                fresh=bool(fresh),
                valid=bool(valid),
                sample_count=int(self._sample_count),
                device_desc=self._device_desc,
                detail=detail,
                timestamp_s=float(self._last_sample_t or now),
            )

    def close(self) -> None:
        self._stop_event.set()
        t = self._thread
        if t is not None and t.is_alive():
            t.join(timeout=1.5)
        self._thread = None
        backend = self._backend
        self._backend = None
        if backend is not None:
            try:
                backend.close()
            except Exception as exc:
                logger.debug("Close IMU backend error: %s", exc)
        with self._lock:
            self._stopped = True
            self._detail = "closed"


class MockImuHeadingAdapter:
    """Deterministic offline IMU heading simulator backed by rover pose/wz providers."""

    def __init__(
        self,
        pose_provider: Callable[[], tuple[float, float, float]],
        *,
        wz_provider: Callable[[], float] | None = None,
        cfg: ImuHeadingConfig | None = None,
        mount_pitch_deg: float = -40.0,
        mount_roll_deg: float = 0.0,
    ) -> None:
        self.pose_provider = pose_provider
        self.wz_provider = wz_provider
        self.cfg = cfg or ImuHeadingConfig()
        self.mount_pitch_deg = float(mount_pitch_deg)
        self.mount_roll_deg = float(mount_roll_deg)

        self._lock = threading.RLock()
        self._yaw_zero_rad = 0.0
        self._yaw_sign = _normalize_sign(self.cfg.yaw_sign)
        self._valid = True
        self._calibrated = False
        self._open = False
        self._reads = 0

    def open(self) -> str:
        with self._lock:
            _x, _y, yaw = self.pose_provider()
            self._yaw_zero_rad = float(yaw)
            self._calibrated = True
            self._open = True
            return "Mock D455F IMU (oblique Mount A simulator)"

    def set_valid(self, valid: bool) -> None:
        with self._lock:
            self._valid = bool(valid)

    def set_yaw_sign(self, sign: float) -> None:
        norm = _normalize_sign(sign)
        with self._lock:
            self._yaw_sign = norm
            self.cfg.yaw_sign = norm

    def zero_heading(self) -> None:
        with self._lock:
            _x, _y, yaw = self.pose_provider()
            self._yaw_zero_rad = float(yaw)

    def wait_until_calibrated(
        self,
        timeout_s: float = 1.0,
        abort_check: Callable[[], bool] | None = None,
    ) -> bool:
        with self._lock:
            return bool(self._open and self._calibrated)

    def calibrate_stationary(
        self,
        duration_s: float | None = None,
        timeout_s: float = 3.0,
        abort_check: Callable[[], bool] | None = None,
    ) -> ImuHeadingState:
        with self._lock:
            if not self._open:
                raise RuntimeError("Mock IMU adapter is not open.")
            _x, _y, yaw = self.pose_provider()
            self._yaw_zero_rad = float(yaw)
            self._calibrated = True
        return self.get_state()

    def get_state(self) -> ImuHeadingState:
        now = time.monotonic()
        with self._lock:
            self._reads += 1
            if not self._open:
                return ImuHeadingState(
                    yaw_rad=0.0,
                    yaw_deg=0.0,
                    wz_rad_s=0.0,
                    pitch_deg=self.mount_pitch_deg,
                    roll_deg=self.mount_roll_deg,
                    calibrated=False,
                    fresh=False,
                    valid=False,
                    sample_count=0,
                    device_desc="Mock D455F IMU",
                    detail="closed",
                    timestamp_s=now,
                )
            _x, _y, yaw = self.pose_provider()
            rel_yaw = self._yaw_sign * wrap_angle_rad(float(yaw) - self._yaw_zero_rad)
            true_wz = float(self.wz_provider()) if self.wz_provider is not None else 0.0
            wz = self._yaw_sign * true_wz
            fresh = bool(self._valid)
            valid = bool(self._valid and self._calibrated)
            detail = "ready" if valid else "simulated_imu_fault"
            return ImuHeadingState(
                yaw_rad=float(rel_yaw),
                yaw_deg=float(math.degrees(rel_yaw)),
                wz_rad_s=float(wz),
                pitch_deg=self.mount_pitch_deg,
                roll_deg=self.mount_roll_deg,
                calibrated=bool(self._calibrated),
                fresh=fresh,
                valid=valid,
                sample_count=int(self._reads),
                device_desc="Mock D455F IMU (oblique Mount A simulator)",
                detail=detail,
                timestamp_s=now,
            )

    def close(self) -> None:
        with self._lock:
            self._open = False
            self._calibrated = False

# -*- coding: utf-8 -*-
"""D455F 内置 IMU（加速度计 / 陀螺仪）独立异步采集线程与姿态角解算。

设计要点：
1. 仅惰性打开 RealSense 设备的 ``Motion Module`` 传感器并挂载原生 ``rs.frame_queue``，
   不触碰 ``RGB Camera`` 与 ``Stereo Module``，既可单独监测 IMU，也可与 D455F
   RGB-D YOLO 识别并发运行而不冲突；
2. 无相机或未接入硬件时支持注入自定义 ``backend_factory`` 进行离线单测。
"""

from __future__ import annotations

from collections import deque
import logging
import math
import threading
import time
from typing import Callable

from PySide6.QtCore import QThread, Signal

logger = logging.getLogger(__name__)

IMU_POLL_SLEEP_S = 0.010
IMU_EMIT_INTERVAL_S = 0.050
IMU_STALL_TIMEOUT_S = 2.500
GRAVITY_EMA_ALPHA = 0.25


def compute_d455f_attitude_deg(ax: float, ay: float, az: float) -> tuple[float, float]:
    """根据 D455F 光学坐标系 (+X 右 / +Y 下 / +Z 前) 加速度向量计算俯仰角与横滚角。

    相机水平正立放置时，加速度计测得反作用支撑重力约为 ``(0, -9.81, 0)``：
    - ``pitch_deg > 0`` 表示镜头抬头（仰角）；
    - ``roll_deg > 0`` 表示机身/镜头向右倾斜。
    """
    norm = math.sqrt(ax * ax + ay * ay + az * az)
    if norm < 1e-6:
        return 0.0, 0.0
    pitch_deg = math.degrees(math.atan2(az, math.hypot(ax, ay)))
    roll_deg = math.degrees(math.atan2(ax, -ay))
    return pitch_deg, roll_deg


class RealSenseMotionBackend:
    """RealSense D455 / D455F Motion Module 原生帧队列采集封装。"""

    def __init__(
        self,
        *,
        max_open_attempts: int = 3,
        retry_delay_s: float = 0.4,
        rs_module=None,
    ) -> None:
        self._rs = None
        self._sensor = None
        self._queue = None
        self.device_desc = ""
        self._max_open_attempts = max(1, int(max_open_attempts))
        self._retry_delay_s = max(0.0, float(retry_delay_s))
        self._rs_module = rs_module

    def _open_once(self, rs, serial: str = "") -> str:
        ctx = rs.context()
        devices = list(ctx.query_devices())
        target_serial = str(serial or "").strip()

        def _matches(dev) -> bool:
            if target_serial:
                return (
                    dev.supports(rs.camera_info.serial_number)
                    and dev.get_info(rs.camera_info.serial_number) == target_serial
                )
            return True

        ordered = sorted(
            [d for d in devices if _matches(d)],
            key=lambda d: 0
            if (
                d.supports(rs.camera_info.name)
                and "D455" in d.get_info(rs.camera_info.name).upper()
            )
            else 1,
        )

        chosen_dev = None
        chosen_sensor = None
        chosen_profiles: dict[str, object] = {}
        for dev in ordered:
            for sensor in dev.query_sensors():
                profs: dict[str, object] = {}
                for prof in sorted(sensor.get_stream_profiles(), key=lambda p: p.fps()):
                    st = prof.stream_type()
                    if (
                        st in (rs.stream.accel, rs.stream.gyro)
                        and prof.format() == rs.format.motion_xyz32f
                    ):
                        profs.setdefault(st.name, prof)
                if set(profs.keys()) == {"accel", "gyro"}:
                    chosen_dev = dev
                    chosen_sensor = sensor
                    chosen_profiles = profs
                    break
            if chosen_sensor is not None:
                break

        if chosen_dev is None or chosen_sensor is None:
            raise RuntimeError("未检测到带可用 IMU (Motion Module) 的 D455F 设备")

        queue = rs.frame_queue(64)
        try:
            chosen_sensor.open(list(chosen_profiles.values()))
            chosen_sensor.start(queue=queue)
        except Exception:
            try:
                chosen_sensor.stop()
            except Exception:
                pass
            try:
                chosen_sensor.close()
            except Exception:
                pass
            raise

        self._rs = rs
        self._sensor = chosen_sensor
        self._queue = queue
        name = (
            chosen_dev.get_info(rs.camera_info.name)
            if chosen_dev.supports(rs.camera_info.name)
            else "RealSense"
        )
        sn = (
            chosen_dev.get_info(rs.camera_info.serial_number)
            if chosen_dev.supports(rs.camera_info.serial_number)
            else ""
        )
        a_fps = chosen_profiles["accel"].fps()
        g_fps = chosen_profiles["gyro"].fps()
        self.device_desc = f"{name} SN:{sn} IMU ({a_fps}/{g_fps}Hz)".strip()
        return self.device_desc

    def open(self, serial: str = "") -> str:
        if self._rs_module is not None:
            rs = self._rs_module
        else:
            import pyrealsense2 as rs

        last_exc: Exception | None = None
        for attempt in range(1, self._max_open_attempts + 1):
            try:
                return self._open_once(rs, serial)
            except Exception as exc:
                last_exc = exc
                msg_low = str(exc).lower()
                if "未检测到" in str(exc) or "no device" in msg_low:
                    raise
                logger.warning(
                    "RealSense D455F Motion Module open attempt %d/%d failed: %s",
                    attempt,
                    self._max_open_attempts,
                    exc,
                )
                if attempt < self._max_open_attempts and self._retry_delay_s > 0.0:
                    time.sleep(self._retry_delay_s * attempt)
        assert last_exc is not None
        raise last_exc

    def poll_samples(self, max_frames: int = 64) -> list[tuple[str, float, float, float]]:
        if self._queue is None or self._rs is None:
            return []
        rs = self._rs
        samples: list[tuple[str, float, float, float]] = []
        for _ in range(max_frames):
            frame = self._queue.poll_for_frame()
            if not frame:
                break
            st = frame.get_profile().stream_type()
            data = frame.as_motion_frame().get_motion_data()
            if st == rs.stream.accel:
                samples.append(("accel", float(data.x), float(data.y), float(data.z)))
            elif st == rs.stream.gyro:
                samples.append(("gyro", float(data.x), float(data.y), float(data.z)))
        return samples

    def close(self) -> None:
        sensor = self._sensor
        self._sensor = None
        self._queue = None
        if sensor is not None:
            try:
                sensor.stop()
            except Exception:
                pass
            try:
                sensor.close()
            except Exception:
                pass


class D455fImuWorker(QThread):
    """D455F IMU 异步读取与姿态滤波发布线程 (~20 Hz UI 更新)。"""

    connected = Signal(str)
    disconnected = Signal()
    imu_ready = Signal(dict)
    error_occurred = Signal(str)

    def __init__(
        self,
        serial: str = "",
        parent=None,
        *,
        backend_factory: Callable[[], object] | None = None,
    ) -> None:
        super().__init__(parent)
        self.serial = str(serial or "").strip()
        self._backend_factory = backend_factory or RealSenseMotionBackend
        self._stop_event = threading.Event()
        self._backend = None

    def request_stop(self) -> None:
        self._stop_event.set()

    def stop(self, timeout_ms: int = 2000) -> None:
        self.request_stop()
        if QThread.currentThread() is not self:
            self.wait(timeout_ms)

    def run(self) -> None:
        backend = self._backend_factory()
        self._backend = backend
        try:
            desc = backend.open(self.serial)
        except Exception as exc:
            try:
                backend.close()
            except Exception:
                pass
            self._backend = None
            self.error_occurred.emit(f"D455F IMU 启动失败: {exc}")
            self.disconnected.emit()
            return

        self.connected.emit(desc)

        accel_times: deque[float] = deque(maxlen=512)
        gyro_times: deque[float] = deque(maxlen=512)
        latest_accel: tuple[float, float, float] | None = None
        latest_gyro: tuple[float, float, float] | None = None
        gravity_ema: tuple[float, float, float] | None = None
        rel_yaw_deg = 0.0
        prev_gyro_batch_t: float | None = None

        started_at = time.monotonic()
        last_sample_at = started_at
        last_emit_at = 0.0

        try:
            while not self._stop_event.is_set():
                samples = backend.poll_samples(64)
                now = time.monotonic()
                gyro_batch: list[tuple[float, float, float]] = []
                if samples:
                    last_sample_at = now
                    for kind, x, y, z in samples:
                        if kind == "accel":
                            latest_accel = (x, y, z)
                            accel_times.append(now)
                            if gravity_ema is None:
                                gravity_ema = (x, y, z)
                            else:
                                a = GRAVITY_EMA_ALPHA
                                gravity_ema = (
                                    (1.0 - a) * gravity_ema[0] + a * x,
                                    (1.0 - a) * gravity_ema[1] + a * y,
                                    (1.0 - a) * gravity_ema[2] + a * z,
                                )
                        elif kind == "gyro":
                            latest_gyro = (x, y, z)
                            gyro_times.append(now)
                            gyro_batch.append((float(x), float(y), float(z)))
                    if gyro_batch:
                        if prev_gyro_batch_t is not None and gravity_ema is not None:
                            dt = now - prev_gyro_batch_t
                            g_norm = math.sqrt(
                                gravity_ema[0] ** 2 + gravity_ema[1] ** 2 + gravity_ema[2] ** 2
                            )
                            if 0.0 < dt <= 0.25 and g_norm > 1.0:
                                mx = sum(g[0] for g in gyro_batch) / len(gyro_batch)
                                my = sum(g[1] for g in gyro_batch) / len(gyro_batch)
                                mz = sum(g[2] for g in gyro_batch) / len(gyro_batch)
                                wz = (
                                    mx * gravity_ema[0] + my * gravity_ema[1] + mz * gravity_ema[2]
                                ) / g_norm
                                rel_yaw_deg += math.degrees(wz * dt)
                        prev_gyro_batch_t = now
                elif now - last_sample_at > IMU_STALL_TIMEOUT_S:
                    self.error_occurred.emit("D455F IMU 数据中断（可能已断开 USB 连接）")
                    break

                cutoff = now - 1.0
                while accel_times and accel_times[0] < cutoff:
                    accel_times.popleft()
                while gyro_times and gyro_times[0] < cutoff:
                    gyro_times.popleft()

                if (
                    latest_accel is not None
                    and latest_gyro is not None
                    and (now - last_emit_at) >= IMU_EMIT_INTERVAL_S
                ):
                    last_emit_at = now
                    gx_g, gy_g, gz_g = gravity_ema or latest_accel
                    pitch_deg, roll_deg = compute_d455f_attitude_deg(gx_g, gy_g, gz_g)
                    self.imu_ready.emit(
                        {
                            "accel": latest_accel,
                            "gyro": latest_gyro,
                            "pitch_deg": pitch_deg,
                            "roll_deg": roll_deg,
                            "rel_yaw_deg": float(rel_yaw_deg),
                            "accel_hz": float(len(accel_times)),
                            "gyro_hz": float(len(gyro_times)),
                            "timestamp": now,
                        }
                    )

                self._stop_event.wait(IMU_POLL_SLEEP_S)
        except Exception as exc:
            self.error_occurred.emit(f"D455F IMU 采集异常: {exc}")
        finally:
            try:
                backend.close()
            except Exception:
                pass
            self._backend = None
            self.disconnected.emit()

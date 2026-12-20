# -*- coding: utf-8 -*-
"""RoverStudio 探测车与贯入仪融合总控入口。

并发架构：
1. ``ChassisSerialWorker``：115200 8N1 被动接收 24B 底盘帧 + E4 SDO 压缩监测，并按住发送 50 Hz 控制帧；
2. ``PenMotorWorker``：19200 8E1 RS485 共享串口同时控制 Slave 1（贯入）与 Slave 2（剪切）；
3. ``DaqSensorWorker``：50 Hz 采集二维力/扭矩，支持 ``RS485 串口 (115200 8N1)`` 与 ``USB-4716 采集卡`` 双模式切换及线程级超限保护；
4. ``AppController``：负责三路串口冲突拦截、作业驻车联锁、全局急停联动与流式 XLSX 导出。
"""

from __future__ import annotations

import ctypes
import itertools
import math
import queue
import sys
import threading
import time
from datetime import datetime
from pathlib import Path

IS_FROZEN = bool(getattr(sys, "frozen", False))
THIS_DIR = Path(__file__).resolve().parent
BUNDLE_DIR = Path(getattr(sys, "_MEIPASS", THIS_DIR))
PROJECT_ROOT = BUNDLE_DIR if IS_FROZEN else THIS_DIR.parent
PEN_ROOT = PROJECT_ROOT / "pen"
PEN_VENDOR = PEN_ROOT / "vendor"

# 注意：不将 pen/apps/penetrometer_control_v2 放入顶层 sys.path，避免同名模块遮蔽。
for module_path in (
    str(PROJECT_ROOT),
    str(PEN_ROOT),
    str(PEN_VENDOR),
    str(BUNDLE_DIR),
    str(THIS_DIR),
):
    if module_path not in sys.path:
        sys.path.insert(0, module_path)

import serial
import serial.tools.list_ports
import numpy as np
from openpyxl import Workbook
from PySide6.QtCore import QObject, QThread, Signal
from PySide6.QtWidgets import QApplication

from chassis_control import ControlSession, resolve_chassis_velocity
from cut_motor_control import CutMotorCommunication, CutMotorController
from daq_sensor import DaqSensorCommunication, DaqSensorController
from d455f_imu import D455fImuWorker
from experiment_recorder import ExperimentRecorder
from main_window import MainWindow, SENSOR_MODE_DAQ, SENSOR_MODE_RS485
from penetration_motor_control import PenetrationMotorCommunication, PenetrationMotorController
from port_selector import (
    choose_chassis_port,
    choose_pen_port,
    choose_sensor_port,
    rank_and_format_ports,
)
from sensor_2 import SensorCommunication, SensorController
from serial_bus import SharedSerialBus
from vision_bridge import (
    VisionBridgeController,
    detect_board_on_vision_frame,
    solve_board_corner_on_vision_frame,
    solve_target_on_vision_frame,
)

WINDOWS_APP_USER_MODEL_ID = "JLU.RoverStudio.FusionControl.V1"
SENSOR_POLL_INTERVAL_S = 0.02
MOTOR_POLL_INTERVAL_S = 0.04
SLAVE_BACKOFF_SECONDS = 2.0
SLAVE_FAIL_THRESHOLD = 2


def configure_windows_app_identity() -> None:
    if sys.platform != "win32":
        return
    try:
        ctypes.windll.shell32.SetCurrentProcessExplicitAppUserModelID(
            WINDOWS_APP_USER_MODEL_ID
        )
    except (AttributeError, OSError):
        pass


def export_points_xlsx(
    filepath: str, headers: list[str], points: list[tuple[float, float, float]]
) -> None:
    wb = Workbook(write_only=True)
    ws = wb.create_sheet(title="data")
    ws.append(headers)
    for row in points:
        ws.append([row[0], row[1], row[2]])
    wb.save(filepath)


class OverloadProtection(QObject):
    """采集线程级拉压力/扭矩超限保护（按实装传感器量程封顶：50.0 N / 2.00 N·m）。"""

    MAX_FORCE_LIMIT_N = 50.0
    MAX_TORQUE_LIMIT_NM = 2.0

    tripped = Signal(str, str, float, float)

    def __init__(
        self,
        stop_callback,
        force_limit_n: float = 50.0,
        torque_limit_nm: float = 2.0,
        enabled: bool = True,
    ) -> None:
        super().__init__()
        self._lock = threading.RLock()
        self._stop_callback = stop_callback
        self._force_limit = self.MAX_FORCE_LIMIT_N
        self._torque_limit = self.MAX_TORQUE_LIMIT_NM
        self._enabled = bool(enabled)
        self._pen_latched = False
        self._cut_latched = False
        self.set_limits(force_limit_n, torque_limit_nm)

    def set_enabled(self, enabled: bool) -> None:
        with self._lock:
            self._enabled = bool(enabled)
            if not self._enabled:
                self._pen_latched = False
                self._cut_latched = False

    def set_limits(self, force_limit_n: float, torque_limit_nm: float) -> None:
        f_val = float(force_limit_n)
        t_val = float(torque_limit_nm)
        with self._lock:
            self._force_limit = (
                max(0.01, min(self.MAX_FORCE_LIMIT_N, f_val))
                if math.isfinite(f_val)
                else self.MAX_FORCE_LIMIT_N
            )
            self._torque_limit = (
                max(0.01, min(self.MAX_TORQUE_LIMIT_NM, t_val))
                if math.isfinite(t_val)
                else self.MAX_TORQUE_LIMIT_NM
            )

    def reset_latches(self) -> None:
        with self._lock:
            self._pen_latched = False
            self._cut_latched = False

    def is_tripped(self) -> bool:
        with self._lock:
            return bool(self._pen_latched or self._cut_latched)

    def get_limits(self) -> tuple[float, float]:
        with self._lock:
            return float(self._force_limit), float(self._torque_limit)

    def observe(self, force_n: float, torque_nm: float) -> None:
        if not (math.isfinite(force_n) and math.isfinite(torque_nm)):
            return
        actions: list[tuple[str, str, float, float]] = []
        with self._lock:
            if not self._enabled:
                return
            if abs(force_n) > self._force_limit:
                if not self._pen_latched:
                    self._pen_latched = True
                    actions.append(("pen", "拉压力", force_n, self._force_limit))
            else:
                self._pen_latched = False

            if abs(torque_nm) > self._torque_limit:
                if not self._cut_latched:
                    self._cut_latched = True
                    actions.append(("cut", "扭矩", torque_nm, self._torque_limit))
            else:
                self._cut_latched = False

        for target, axis_name, value, limit in actions:
            self._stop_callback(target)
            self.tripped.emit(target, axis_name, value, limit)


class ChassisSerialWorker(QThread):
    """底盘 115200 8N1 串口收发、高分辨里程积分与纯直线定距闭环线程。"""

    opened = Signal()
    update = Signal(dict)
    error = Signal(str)
    distance_move_finished = Signal(bool, str, dict)

    def __init__(
        self,
        port: str,
        parent=None,
        *,
        odom_scale: float = 1.0,
        clock=None,
    ) -> None:
        super().__init__(parent)
        self.port = port
        self.session = ControlSession(clock=clock) if clock is not None else ControlSession()
        self._odom_lock = threading.RLock()
        scale = float(odom_scale)
        self._odom_scale = scale if (math.isfinite(scale) and 0.5 <= scale <= 2.0) else 1.0
        self._odom_x_mm = 0.0
        self._odom_vx_mm_s = 0.0
        self._last_odom_t: float | None = None
        self._odom_valid_t: float | None = None
        self._last_valid_frames = 0
        self._last_sdo_frames = 0
        self._odom_source = "legacy_vx_mm_s"
        self._odom_stale_wheels: tuple[str, ...] = ()
        self._distance_move: dict | None = None
        self._continuous_drive: dict | None = None
        self._last_move_status = "idle"
        self._last_move_summary: dict | None = None

    def set_odom_scale(self, scale: float) -> None:
        val = float(scale)
        with self._odom_lock:
            self._odom_scale = val if (math.isfinite(val) and 0.5 <= val <= 2.0) else 1.0

    def _update_odometry(self, now: float) -> None:
        snap = self.session.snapshot()
        telem = snap.get("telemetry")
        motor_monitoring = snap.get("motor_monitoring")
        valid_frames = int(snap.get("valid_frames", 0) or 0)
        sdo_frames = int(snap.get("sdo_frames", 0) or 0)

        with self._odom_lock:
            got_24b = telem is not None and valid_frames > self._last_valid_frames
            got_sdo_only = valid_frames == 0 and sdo_frames > self._last_sdo_frames
            if not (got_24b or got_sdo_only):
                return
            self._last_valid_frames = max(self._last_valid_frames, valid_frames)
            self._last_sdo_frames = max(self._last_sdo_frames, sdo_frames)

            resolved = resolve_chassis_velocity(telem, motor_monitoring)
            if resolved is None:
                return
            vx_m_s = float(resolved["vx_m_s"])
            dt = (
                min(max(0.0, now - self._last_odom_t), 0.25)
                if self._last_odom_t is not None
                else 0.0
            )
            v_mm_s = vx_m_s * 1000.0 * self._odom_scale
            self._odom_x_mm += v_mm_s * dt
            self._odom_vx_mm_s = v_mm_s
            self._last_odom_t = now
            self._odom_valid_t = now
            self._odom_source = str(resolved["source"])
            self._odom_stale_wheels = tuple(resolved.get("stale_wheels") or ())

    def zero_odom(self) -> tuple[bool, str]:
        with self._odom_lock:
            if self._distance_move is not None or self._continuous_drive is not None:
                return False, "底盘持续直行或定距移动进行中，请先停止后再清零里程"
            self._odom_x_mm = 0.0
            self._last_odom_t = self.session.clock()
            self._last_move_status = "idle"
            self._last_move_summary = None
        return True, "底盘纵向里程已清零 (X=0.0 mm)"

    def is_distance_move_active(self) -> bool:
        with self._odom_lock:
            return self._distance_move is not None

    def is_continuous_drive_active(self) -> bool:
        with self._odom_lock:
            return self._continuous_drive is not None

    def start_distance_move(
        self,
        distance_mm: float,
        speed_mm_s: float,
        *,
        pos_tol_mm: float = 1.5,
        source: str = "手动定距",
    ) -> tuple[bool, str]:
        target_dist = float(distance_mm)
        speed_mag = abs(float(speed_mm_s))
        if not math.isfinite(target_dist) or abs(target_dist) > 5000.0:
            return False, f"目标位移 {target_dist:.1f} mm 超出 ±5000.0 mm 安全范围"
        if not math.isfinite(speed_mag) or not (1.0 <= speed_mag <= 100.0):
            return False, f"底盘线速度 {speed_mag:.1f} mm/s 超出 1.0~100.0 mm/s 范围"

        emit_finished: tuple[bool, str, dict] | None = None
        with self._odom_lock:
            now = self.session.clock()
            fresh = self._odom_valid_t is not None and (now - self._odom_valid_t) <= 0.6
            if not fresh:
                return False, "底盘里程反馈尚未就绪或已过期，暂无法执行定距移动"
            if abs(target_dist) <= float(pos_tol_mm):
                self._continuous_drive = None
                self.session.stop("目标位移已在容差内")
                summary = {
                    "target_mm": target_dist,
                    "traveled_mm": 0.0,
                    "remaining_mm": target_dist,
                    "progress_pct": 100.0,
                    "odom_source": self._odom_source,
                    "stale_wheels": list(self._odom_stale_wheels),
                    "source": source,
                }
                self._distance_move = None
                self._last_move_status = "completed"
                self._last_move_summary = dict(summary)
                emit_finished = (
                    True,
                    f"目标位移 {target_dist:+.1f} mm 已在 ±{pos_tol_mm:.1f} mm 容差内",
                    summary,
                )
            else:
                self._continuous_drive = None
                self._distance_move = {
                    "start_x_mm": self._odom_x_mm,
                    "target_mm": target_dist,
                    "sign": 1.0 if target_dist >= 0.0 else -1.0,
                    "speed_mm_s": speed_mag,
                    "pos_tol_mm": float(pos_tol_mm),
                    "wrong_dir_limit_mm": max(8.0, float(pos_tol_mm) * 4.0),
                    "start_t": now,
                    "timeout_s": max(20.0, (abs(target_dist) / speed_mag) * 2.5 + 10.0),
                    "last_cmd_t": -float("inf"),
                    "source": str(source),
                }
                self._last_move_status = "moving"
                self._last_move_summary = None

        if emit_finished is not None:
            self.distance_move_finished.emit(*emit_finished)
            return True, emit_finished[1]

        self._step_distance_move(self.session.clock())
        dir_txt = "前进" if target_dist >= 0.0 else "后退"
        return True, f"定距{dir_txt}启动 ({source})：目标 {target_dist:+.1f} mm @ {speed_mag:.1f} mm/s (Wz=0)"

    def cancel_distance_move(
        self,
        reason: str = "已停止底盘定距移动",
        *,
        emit_signal: bool = True,
    ) -> bool:
        summary: dict | None = None
        had_active = False
        with self._odom_lock:
            if self._distance_move is not None:
                had_active = True
                mv = self._distance_move
                traveled = self._odom_x_mm - mv["start_x_mm"]
                target = mv["target_mm"]
                pct = max(0.0, min(100.0, abs(traveled) / max(1e-6, abs(target)) * 100.0))
                summary = {
                    "target_mm": target,
                    "traveled_mm": traveled,
                    "remaining_mm": target - traveled,
                    "progress_pct": pct,
                    "odom_source": self._odom_source,
                    "stale_wheels": list(self._odom_stale_wheels),
                    "source": mv["source"],
                }
                self._distance_move = None
                self._last_move_status = "stopped"
                self._last_move_summary = dict(summary)
        self.session.stop(reason)
        if had_active and emit_signal and summary is not None:
            self.distance_move_finished.emit(False, reason, summary)
        return had_active

    def _step_distance_move(self, now: float) -> None:
        finished_payload: tuple[bool, str, dict] | None = None
        cmd_vx_m_s: float | None = None
        with self._odom_lock:
            mv = self._distance_move
            if mv is None:
                return
            traveled = self._odom_x_mm - mv["start_x_mm"]
            target = mv["target_mm"]
            remaining = target - traveled
            sign = mv["sign"]
            pct = max(0.0, min(100.0, (sign * traveled) / max(1e-6, abs(target)) * 100.0))
            summary = {
                "target_mm": target,
                "traveled_mm": traveled,
                "remaining_mm": remaining,
                "progress_pct": pct,
                "odom_source": self._odom_source,
                "stale_wheels": list(self._odom_stale_wheels),
                "source": mv["source"],
            }
            fresh = self._odom_valid_t is not None and (now - self._odom_valid_t) <= 0.6
            if not fresh:
                self._distance_move = None
                self._last_move_status = "error"
                self._last_move_summary = dict(summary)
                msg = f"定距期间底盘里程反馈中断（已走 {traveled:+.1f}/{target:+.1f} mm），已自动刹停"
                self.session.stop(msg)
                finished_payload = (False, msg, summary)
            elif sign * traveled < -mv["wrong_dir_limit_mm"]:
                self._distance_move = None
                self._last_move_status = "error"
                self._last_move_summary = dict(summary)
                msg = (
                    f"底盘里程方向异常已自动急停：目标 {target:+.1f} mm，实测 {traveled:+.1f} mm"
                )
                self.session.stop(msg)
                finished_payload = (False, msg, summary)
            elif sign * remaining <= mv["pos_tol_mm"]:
                self._distance_move = None
                self._last_move_status = "completed"
                summary["progress_pct"] = 100.0
                self._last_move_summary = dict(summary)
                msg = f"定距到位 ({mv['source']})：目标 {target:+.1f} mm，实测 {traveled:+.1f} mm"
                self.session.stop(msg)
                finished_payload = (True, msg, summary)
            elif (now - mv["start_t"]) > mv["timeout_s"]:
                self._distance_move = None
                self._last_move_status = "error"
                self._last_move_summary = dict(summary)
                msg = f"定距移动超时（已走 {traveled:+.1f}/{target:+.1f} mm），已自动停止"
                self.session.stop(msg)
                finished_payload = (False, msg, summary)
            elif (now - mv["last_cmd_t"]) >= 0.045:
                mv["last_cmd_t"] = now
                taper = max(min(mv["speed_mm_s"], 8.0), abs(remaining) * 1.2)
                cmd_mag = min(mv["speed_mm_s"], taper)
                vx_q = round((sign * cmd_mag) / 1000.0, 3)
                if abs(vx_q) < 0.001:
                    vx_q = sign * 0.001
                cmd_vx_m_s = max(-0.1, min(0.1, vx_q))

        if cmd_vx_m_s is not None:
            self._drive_linear_session(cmd_vx_m_s, "底盘纯直线定距控制中 (Wz=0)")

        if finished_payload is not None:
            self.distance_move_finished.emit(*finished_payload)

    def _drive_linear_session(self, cmd_vx_m_s: float, reason_text: str) -> None:
        eff_dur = 5.0
        with self.session.lock:
            self.session.heartbeat()
            now_s = self.session.clock()
            cur_target = self.session.target
            rem_t = float(self.session.deadline - now_s)
            if cur_target == (0.0, 0.0) or rem_t <= 1.0:
                self.session.start(cmd_vx_m_s, 0.0, eff_dur)
            else:
                self.session.update_target(cmd_vx_m_s, 0.0, duration=eff_dur)
                self.session.heartbeat()
            if self.session.target != (0.0, 0.0):
                self.session.reason = reason_text

    def start_continuous_drive(
        self, direction: int, speed_mm_s: float, *, hold_mode: bool = False
    ) -> tuple[bool, str]:
        sign = 1.0 if int(direction) >= 0 else -1.0
        speed_mag = abs(float(speed_mm_s))
        if not math.isfinite(speed_mag) or not (1.0 <= speed_mag <= 100.0):
            return False, f"底盘线速度 {speed_mag:.1f} mm/s 超出 1.0~100.0 mm/s 范围"
        with self.session.lock:
            enabled = bool(self.session.enabled and not self.session.closing)
        if not enabled:
            return False, "底盘串口尚未使能，请先等待连接完成"
        if self.is_distance_move_active():
            self.cancel_distance_move("持续直行接管，已停止定距移动", emit_signal=False)
        vx_q = round((sign * speed_mag) / 1000.0, 3)
        if abs(vx_q) < 0.001:
            vx_q = sign * 0.001
        cmd_vx_m_s = max(-0.1, min(0.1, vx_q))
        now = self.session.clock()
        with self._odom_lock:
            self._continuous_drive = {
                "direction": 1 if sign > 0 else -1,
                "speed_mm_s": speed_mag,
                "vx_m_s": cmd_vx_m_s,
                "start_x_mm": self._odom_x_mm,
                "start_t": now,
                "last_cmd_t": -float("inf"),
                "hold_mode": bool(hold_mode),
                "hold_lease_until": (now + 0.35) if hold_mode else None,
            }
        self._step_continuous_drive(self.session.clock())
        dir_txt = "前进" if sign > 0 else "后退"
        mode_lbl = "长按" if hold_mode else "持续"
        return True, f"底盘{mode_lbl}{dir_txt}启动：Vx={cmd_vx_m_s * 1000.0:+.1f} mm/s (Wz=0)"

    def refresh_continuous_hold_lease(self, lease_s: float = 0.35) -> None:
        with self._odom_lock:
            if self._continuous_drive is not None and self._continuous_drive.get("hold_mode"):
                self._continuous_drive["hold_lease_until"] = self.session.clock() + float(lease_s)

    def stop_continuous_drive(
        self,
        reason: str = "已停止底盘持续直行",
        *,
        clear_session: bool = True,
    ) -> bool:
        with self._odom_lock:
            had_active = self._continuous_drive is not None
            self._continuous_drive = None
        if clear_session:
            self.session.stop(reason)
        return had_active

    def cancel_all_auto_motion(
        self,
        reason: str = "已停止底盘自动运动",
        *,
        emit_signal: bool = False,
    ) -> bool:
        had_dist = self.cancel_distance_move(reason, emit_signal=emit_signal)
        had_cont = self.stop_continuous_drive(reason, clear_session=False)
        return had_dist or had_cont

    def _step_continuous_drive(self, now: float) -> None:
        cmd_vx_m_s: float | None = None
        dir_val = 1
        is_hold = False
        expired_hold = False
        with self._odom_lock:
            cd = self._continuous_drive
            if cd is None:
                return
            lease_until = cd.get("hold_lease_until")
            if cd.get("hold_mode") and lease_until is not None and now > float(lease_until):
                self._continuous_drive = None
                expired_hold = True
            elif (now - cd["last_cmd_t"]) >= 0.045:
                cd["last_cmd_t"] = now
                cmd_vx_m_s = float(cd["vx_m_s"])
                dir_val = int(cd["direction"])
                is_hold = bool(cd.get("hold_mode"))
        if expired_hold:
            self.session.stop("底盘长按保活超时，已自动停止")
            return
        if cmd_vx_m_s is not None:
            dir_txt = "前进" if dir_val >= 0 else "后退"
            mode_lbl = "长按" if is_hold else "持续"
            self._drive_linear_session(cmd_vx_m_s, f"底盘纯直线{mode_lbl}{dir_txt}中 (Wz=0)")

    def build_snapshot(self) -> dict:
        snap = self.session.snapshot()
        now = self.session.clock()
        with self._odom_lock:
            fresh = self._odom_valid_t is not None and (now - self._odom_valid_t) <= 0.6
            snap["odom"] = {
                "x_mm": self._odom_x_mm,
                "vx_mm_s": self._odom_vx_mm_s,
                "scale": self._odom_scale,
                "valid": fresh,
                "odom_source": self._odom_source,
                "stale_wheels": list(self._odom_stale_wheels),
            }
            mv = self._distance_move
            if mv is not None:
                traveled = self._odom_x_mm - mv["start_x_mm"]
                target = mv["target_mm"]
                pct = max(0.0, min(100.0, (mv["sign"] * traveled) / max(1e-6, abs(target)) * 100.0))
                snap["distance_move"] = {
                    "active": True,
                    "status": "moving",
                    "target_mm": target,
                    "traveled_mm": traveled,
                    "remaining_mm": target - traveled,
                    "progress_pct": pct,
                    "source": mv["source"],
                }
            elif self._last_move_summary is not None:
                snap["distance_move"] = {
                    "active": False,
                    "status": self._last_move_status,
                    **self._last_move_summary,
                }
            else:
                snap["distance_move"] = {"active": False, "status": self._last_move_status, "progress_pct": 0.0}
            cd = self._continuous_drive
            if cd is not None:
                snap["continuous_drive"] = {
                    "active": True,
                    "direction": int(cd["direction"]),
                    "speed_mm_s": float(cd["speed_mm_s"]),
                    "vx_m_s": float(cd["vx_m_s"]),
                    "traveled_mm": self._odom_x_mm - float(cd["start_x_mm"]),
                    "mode": "hold" if cd.get("hold_mode") else "click",
                }
            else:
                snap["continuous_drive"] = {
                    "active": False,
                    "direction": 0,
                    "speed_mm_s": 0.0,
                    "vx_m_s": 0.0,
                    "traveled_mm": 0.0,
                    "mode": "idle",
                }
        return snap

    def run(self) -> None:
        link = None
        failure = None
        try:
            link = serial.Serial(port=None, baudrate=115200, timeout=0, write_timeout=0.05)
            link.dtr = False
            link.rts = False
            link.port = self.port
            link.open()
            self.opened.emit()
            next_update = 0.0
            while True:
                now_clk = self.session.clock()
                with self.session.lock:
                    closing_flag = self.session.closing
                if not closing_flag:
                    self._step_distance_move(now_clk)
                    self._step_continuous_drive(now_clk)
                self.session.tick(link)
                waiting = link.in_waiting
                if waiting:
                    data = link.read(min(waiting, 4096))
                    if data:
                        self.session.receive(data)
                        self._update_odometry(self.session.clock())
                with self.session.lock:
                    finished = self.session.closing and not self.session.pending_stop
                if finished:
                    break
                now = time.monotonic()
                if now >= next_update:
                    self.update.emit(self.build_snapshot())
                    next_update = now + 0.1
                self.msleep(5)
        except Exception as exc:
            self.cancel_all_auto_motion(f"底盘串口异常：{exc}", emit_signal=False)
            failure = f"底盘串口错误：{exc}。运动已取消。"
            if link is not None and link.is_open:
                errors = self.session.best_effort_stop(link)
                if errors:
                    failure += " 零速帧未能全部写入，请用现场断电停车。"
        finally:
            self.cancel_all_auto_motion("串口线程退出", emit_signal=False)
            self.session.enabled = False
            if link is not None:
                try:
                    link.close()
                except Exception as exc:
                    failure = (failure or "") + f" 关闭底盘串口失败：{exc}"
            self.update.emit(self.build_snapshot())
            if failure:
                self.error.emit(failure)


class DaqSensorWorker(QThread):
    """50 Hz 二维力/扭矩采集线程（支持 RS485 115200 串口与 USB-4716 采集卡双模式）。"""

    connected = Signal(str)
    disconnected = Signal()
    data_ready = Signal(float, float)
    error_occurred = Signal(str)

    def __init__(
        self,
        protection: OverloadProtection | None = None,
        parent=None,
        *,
        mode: str = SENSOR_MODE_DAQ,
        port: str = "",
        slave_address: int = 1,
        recorder_getter=None,
    ) -> None:
        super().__init__(parent)
        self._protection = protection
        self.mode = SENSOR_MODE_RS485 if str(mode).lower() == SENSOR_MODE_RS485 else SENSOR_MODE_DAQ
        self.port = str(port or "")
        self.slave_address = int(slave_address)
        self._recorder_getter = recorder_getter
        if self.mode == SENSOR_MODE_DAQ:
            self._comm = DaqSensorCommunication()
            self.controller = DaqSensorController(self._comm)
        else:
            self._comm = None
            self.controller = None
        self._zero_queue: queue.SimpleQueue[str] = queue.SimpleQueue()
        self._stop_event = threading.Event()
        self._last_error = ""
        self._last_error_at = 0.0

    def request_stop(self) -> None:
        self._stop_event.set()

    def stop(self, timeout_ms: int = 2000) -> None:
        self.request_stop()
        if QThread.currentThread() is not self:
            self.wait(timeout_ms)

    def _enqueue_zero(self, action: str) -> None:
        if self.isRunning():
            self._zero_queue.put(action)
            return
        if self.controller is not None:
            getattr(self.controller, f"zero_{action}")()

    def zero_force(self) -> None:
        self._enqueue_zero("force")

    def zero_torque(self) -> None:
        self._enqueue_zero("torque")

    def zero_all(self) -> None:
        self._enqueue_zero("all")

    def _drain_zero_queue(self) -> None:
        while True:
            try:
                action = self._zero_queue.get_nowait()
            except queue.Empty:
                break
            if self.controller is None:
                continue
            try:
                getattr(self.controller, f"zero_{action}")()
            except Exception as exc:
                self._emit_error_limited(f"传感器清零异常: {exc}")

    def _emit_error_limited(self, message: str) -> None:
        now = time.monotonic()
        if message != self._last_error or now - self._last_error_at >= 1.0:
            self._last_error = message
            self._last_error_at = now
            self.error_occurred.emit(message)

    def run(self) -> None:
        baud = getattr(SensorCommunication, "BAUDRATE", 19200)
        probe_ok = True
        try:
            if self.mode == SENSOR_MODE_RS485:
                if not self.port:
                    raise ValueError("未指定 RS485 传感器串口")
                self._comm = SensorCommunication(self.port, slave_address=self.slave_address)
                self.controller = SensorController(self._comm)
                if hasattr(self._comm, "autodetect_baudrate"):
                    baud, probe_ok = self._comm.autodetect_baudrate()
                else:
                    baud = getattr(self._comm, "baudrate", baud)
                desc = f"RS485 {self.port} ({baud} 8N1)"
            else:
                desc = self._comm.connect()
            self.connected.emit(desc)
            if self.mode == SENSOR_MODE_RS485 and not probe_ok:
                self._emit_error_limited(
                    f"RS485 传感器 ({self.port}) 暂无应答，请检查线缆接触与供电；恢复后将自动重连"
                )
        except Exception as exc:
            if self._comm is not None:
                try:
                    self._comm.close()
                except Exception:
                    pass
            label = f"RS485 传感器 ({self.port or '未选口'})" if self.mode == SENSOR_MODE_RS485 else "USB-4716"
            self.error_occurred.emit(f"{label} 连接失败: {exc}")
            self.disconnected.emit()
            return

        next_tick = time.monotonic()
        consecutive_failures = 0
        sensor_online = probe_ok
        try:
            while not self._stop_event.is_set():
                self._drain_zero_queue()
                try:
                    force_n, torque_nm = self.controller.read_calibrated()
                    if self.mode == SENSOR_MODE_RS485 and not sensor_online:
                        sensor_online = True
                        cur_baud = getattr(self._comm, "baudrate", baud)
                        self.connected.emit(f"RS485 {self.port} ({cur_baud} 8N1)")
                    consecutive_failures = 0
                    self._last_error = ""
                    if self._protection is not None:
                        self._protection.observe(force_n, torque_nm)
                    rec = self._recorder_getter() if self._recorder_getter is not None else None
                    if rec is not None:
                        offsets = getattr(self.controller, "offsets", (0.0, 0.0))
                        raw_f = float(force_n) + float(offsets[0])
                        raw_t = float(torque_nm) + float(offsets[1])
                        tripped = (
                            self._protection.is_tripped()
                            if self._protection is not None
                            else False
                        )
                        rec.record_sensor(
                            raw_f,
                            raw_t,
                            force_zeroed_n=force_n,
                            torque_zeroed_nm=torque_nm,
                            overload_tripped=tripped,
                            valid=True,
                            t_mono_ns=time.monotonic_ns(),
                        )
                    self.data_ready.emit(force_n, torque_nm)
                except Exception as exc:
                    rec = self._recorder_getter() if self._recorder_getter is not None else None
                    if rec is not None:
                        rec.record_sensor(
                            None,
                            None,
                            force_zeroed_n=None,
                            torque_zeroed_nm=None,
                            overload_tripped=False,
                            valid=False,
                            t_mono_ns=time.monotonic_ns(),
                        )
                    if self.mode == SENSOR_MODE_RS485:
                        consecutive_failures += 1
                        sensor_online = False
                        if (
                            consecutive_failures % 15 == 0
                            and hasattr(self._comm, "autodetect_baudrate")
                            and not self._stop_event.is_set()
                        ):
                            detected_baud, ok = self._comm.autodetect_baudrate()
                            if ok:
                                baud = detected_baud
                                sensor_online = True
                                consecutive_failures = 0
                                self._last_error = ""
                                self.connected.emit(f"RS485 {self.port} ({baud} 8N1)")
                                continue
                    self._emit_error_limited(f"传感器采集异常: {exc}")

                next_tick += SENSOR_POLL_INTERVAL_S
                delay = next_tick - time.monotonic()
                if delay > 0:
                    self._stop_event.wait(delay)
                else:
                    next_tick = time.monotonic()
        finally:
            if self._comm is not None:
                self._comm.close()
            self.disconnected.emit()


SensorWorker = DaqSensorWorker


class PenMotorWorker(QThread):
    """独占 RS485 共享串口的贯入/剪切电机控制与编码器轮询线程。"""

    connected = Signal(str)
    disconnected = Signal()
    encoders_ready = Signal(object, object)
    command_done = Signal(str)
    error_occurred = Signal(str)

    def __init__(
        self,
        port: str,
        parent=None,
        *,
        pen_drive_config: dict | None = None,
        recorder_getter=None,
    ) -> None:
        super().__init__(parent)
        self.port = port
        self._stop_event = threading.Event()
        self._commands: queue.PriorityQueue = queue.PriorityQueue()
        self._seq = itertools.count()
        self._cmd_lock = threading.Lock()
        self.pen_ctrl: PenetrationMotorController | None = None
        self.cut_ctrl: CutMotorController | None = None
        self._initial_pen_drive_config = dict(pen_drive_config) if pen_drive_config else None
        self._recorder_getter = recorder_getter
        self._poll_hold_until = 0.0
        self._fail_counts = {"pen": 0, "cut": 0}
        self._backoff_until = {"pen": 0.0, "cut": 0.0}

    def submit(self, command: str, *args, urgent: bool = False) -> None:
        with self._cmd_lock:
            if urgent and command in {"emergency_all", "pen_stop", "cut_stop", "disconnect"}:
                kept = []
                while True:
                    try:
                        item = self._commands.get_nowait()
                    except queue.Empty:
                        break
                    if item[2] in {"emergency_all", "pen_stop", "cut_stop", "disconnect"}:
                        kept.append(item)
                for item in kept:
                    self._commands.put(item)
            priority = -100 if urgent else 10
            self._commands.put((priority, next(self._seq), command, args))

    def stop(self, timeout_ms: int = 2500) -> None:
        self.submit("disconnect", urgent=True)
        self._stop_event.set()
        if QThread.currentThread() is not self:
            self.wait(timeout_ms)

    def _reset_backoff(self, target: str) -> None:
        self._fail_counts[target] = 0
        self._backoff_until[target] = 0.0

    def _execute(self, command: str, args: tuple) -> None:
        if command == "disconnect":
            self._stop_event.set()
            return
        if self.pen_ctrl is None or self.cut_ctrl is None:
            return

        if command.startswith("pen_"):
            self._reset_backoff("pen")
        elif command.startswith("cut_"):
            self._reset_backoff("cut")
        elif command == "emergency_all":
            self._reset_backoff("pen")
            self._reset_backoff("cut")

        if command == "emergency_all":
            self._poll_hold_until = 0.0
            errors = []
            for label, fn in (
                ("贯入", lambda: self.pen_ctrl.stop_motor(1)),
                ("剪切", lambda: self.cut_ctrl.stop_motor()),
            ):
                try:
                    fn()
                except Exception as exc:
                    errors.append(f"{label}:{exc}")
            if errors:
                raise RuntimeError("机构急停部分异常: " + "; ".join(errors))
            self.command_done.emit("已发送贯入+剪切急停")
            return

        dispatch = {
            "pen_up_dist": lambda spd, dst: self.pen_ctrl.move_distance_up(spd, dst),
            "pen_down_dist": lambda spd, dst: self.pen_ctrl.move_distance_down(spd, dst),
            "pen_up_sustain": lambda spd: self.pen_ctrl.move_sustain_up(spd),
            "pen_down_sustain": lambda spd: self.pen_ctrl.move_sustain_down(spd),
            "pen_stop": lambda: self.pen_ctrl.stop_motor(0),
            "pen_home": lambda spd: self.pen_ctrl.return_to_encoder_zero(spd),
            "pen_zero_pos": lambda: self.pen_ctrl.reset_data(),
            "pen_set_drive_config": lambda cfg: self.pen_ctrl.configure_drive(**cfg),
            "cut_cw_dist": lambda spd, ang: self.cut_ctrl.move_clockwise_angle(spd, ang),
            "cut_ccw_dist": lambda spd, ang: self.cut_ctrl.move_anticlockwise_angle(spd, ang),
            "cut_cw_sustain": lambda spd: self.cut_ctrl.move_clockwise_sustain(spd),
            "cut_ccw_sustain": lambda spd: self.cut_ctrl.move_anticlockwise_sustain(spd),
            "cut_stop": lambda: self.cut_ctrl.stop_motor(),
            "cut_home": lambda spd: self.cut_ctrl.return_to_encoder_zero(spd),
            "cut_zero_pos": lambda: self.cut_ctrl.reset_data(),
        }
        handler = dispatch.get(command)
        if handler is None:
            raise ValueError(f"未知机构指令: {command}")
        handler(*args)
        if command in {
            "pen_up_dist",
            "pen_down_dist",
            "pen_up_sustain",
            "pen_down_sustain",
            "pen_home",
        }:
            self._poll_hold_until = max(
                self._poll_hold_until,
                time.monotonic() + self.pen_ctrl.recommended_accel_quiet_window_s(),
            )
        elif command == "pen_stop":
            self._poll_hold_until = 0.0
        self.command_done.emit(f"已执行: {command}")

    def _poll_slave(self, key: str, reader) -> float | None:
        now = time.monotonic()
        if now < self._backoff_until[key]:
            return None
        try:
            value = float(reader())
            self._fail_counts[key] = 0
            return value
        except Exception:
            self._fail_counts[key] += 1
            if self._fail_counts[key] >= SLAVE_FAIL_THRESHOLD:
                self._backoff_until[key] = now + SLAVE_BACKOFF_SECONDS
            return None

    def run(self) -> None:
        try:
            ser, lock = SharedSerialBus.open_port(self.port)
            pen_comm = PenetrationMotorCommunication(ser, slave_address=1, bus_lock=lock)
            cut_comm = CutMotorCommunication(ser, slave_address=2, bus_lock=lock)
            self.pen_ctrl = PenetrationMotorController(pen_comm)
            if self._initial_pen_drive_config:
                self.pen_ctrl.configure_drive(**self._initial_pen_drive_config)
            try:
                self.pen_ctrl.sync_from_hardware()
            except Exception as sync_exc:
                self.error_occurred.emit(f"贯入驱动状态同步警告: {sync_exc}")
            self.cut_ctrl = CutMotorController(cut_comm)
            self.connected.emit(self.port)
        except Exception as exc:
            self.error_occurred.emit(f"机构串口 {self.port} 打开失败: {exc}")
            self.disconnected.emit()
            return

        next_poll = time.monotonic()
        try:
            while not self._stop_event.is_set():
                try:
                    _prio, _seq, cmd, args = self._commands.get(timeout=0.015)
                    try:
                        self._execute(cmd, args)
                    except Exception as exc:
                        self.error_occurred.emit(f"机构指令 {cmd} 失败: {exc}")
                    continue
                except queue.Empty:
                    pass

                now = time.monotonic()
                if now >= next_poll:
                    next_poll = now + MOTOR_POLL_INTERVAL_S
                    if now < self._poll_hold_until:
                        continue
                    pen_mm = self._poll_slave("pen", self.pen_ctrl.get_position_mm)
                    cut_deg = self._poll_slave("cut", self.cut_ctrl.get_angle_deg)
                    rec = self._recorder_getter() if self._recorder_getter is not None else None
                    if rec is not None:
                        rec.record_axes(
                            pen_mm,
                            cut_deg,
                            pen_fresh=(pen_mm is not None),
                            cut_fresh=(cut_deg is not None),
                            t_mono_ns=time.monotonic_ns(),
                        )
                    if pen_mm is not None or cut_deg is not None:
                        self.encoders_ready.emit(pen_mm, cut_deg)
        finally:
            SharedSerialBus.close_port(self.port)
            self.pen_ctrl = None
            self.cut_ctrl = None
            self.disconnected.emit()


class AppController(QObject):
    """融合控制调度中心：双串口校验、驻车联锁、全局急停、采集导出与优雅退出。"""

    def __init__(self, window: MainWindow) -> None:
        super().__init__()
        self.window = window
        self.chassis_worker: ChassisSerialWorker | None = None
        self.pen_motor_worker: PenMotorWorker | None = None
        self.sensor_worker: DaqSensorWorker | None = None
        self.imu_worker: D455fImuWorker | None = None
        self._chassis_error = ""
        self._close_pending = False

        force_lim, torque_lim = self.window.get_limits()
        self.protection = OverloadProtection(
            stop_callback=self._on_overload_stop,
            force_limit_n=force_lim,
            torque_limit_nm=torque_lim,
            enabled=self.window.is_overload_protection_enabled(),
        )
        self.protection.tripped.connect(self._on_overload_tripped)

        self._park_interlock_enabled = self.window.is_park_interlock_enabled()
        self._pen_motion_active = False
        self._pen_acq_active = False
        self._cut_acq_active = False
        self._pen_acq_start = 0.0
        self._cut_acq_start = 0.0
        self._latest_pen_mm = 0.0
        self._latest_cut_deg = 0.0
        self._latest_pen_fresh = False
        self._latest_cut_fresh = False
        self._latest_force_n: float | None = None
        self._latest_torque_nm: float | None = None
        self._peak_abs_force_n = 0.0
        self._peak_abs_torque_nm = 0.0
        self._latest_chassis_state: dict = {}
        self._latest_imu_data: dict | None = None
        self._latest_vision_frame = None
        self._latest_board_detection: dict | None = None
        self._active_vision_target: dict | None = None
        self._chassis_odom_scale = 1.0
        self._port_hwids: dict[str, str] = {}
        self._steering_hold_expired = False
        self.experiment_recorder: ExperimentRecorder | None = None

        self.vision_controller = VisionBridgeController(self)

        self._bind_signals()
        self.refresh_ports()
        calib_data = self.window.vision_panel.get_extrinsics_data()
        if calib_data is not None:
            self._apply_extrinsics_to_chassis(calib_data, log_msg=True)

    def _bind_signals(self) -> None:
        w = self.window
        w.ports_refresh_requested.connect(self.refresh_ports)
        w.chassis_port_selected.connect(self._on_chassis_port_selected)
        w.pen_port_selected.connect(self._on_pen_port_selected)
        w.sensor_port_selected.connect(self._on_sensor_port_selected)
        w.sensor_mode_changed.connect(self._on_sensor_mode_changed)
        w.chassis_connect_requested.connect(self.connect_chassis)
        w.chassis_disconnect_requested.connect(self.disconnect_chassis)
        w.pen_motor_connect_requested.connect(self.connect_pen_motor)
        w.pen_motor_disconnect_requested.connect(self.disconnect_pen_motor)
        w.sensor_connect_requested.connect(self.connect_sensor)
        w.sensor_disconnect_requested.connect(self.disconnect_sensor)
        w.imu_connect_requested.connect(lambda: self.connect_imu())
        w.imu_disconnect_requested.connect(self.disconnect_imu)
        w.connect_all_requested.connect(self.connect_all)
        w.disconnect_all_requested.connect(self.disconnect_all)

        w.chassis_start_motion_requested.connect(self.start_chassis_motion)
        w.chassis_heartbeat_requested.connect(self.heartbeat_chassis_motion)
        w.chassis_stop_requested.connect(self.stop_chassis_motion)
        w.chassis_steering_started.connect(self.start_chassis_steering)
        w.chassis_steering_changed.connect(self.update_chassis_steering)
        w.chassis_steering_released.connect(self.stop_chassis_motion)
        w.chassis_continuous_drive_requested.connect(self.start_chassis_continuous_drive)
        w.chassis_hold_drive_requested.connect(
            lambda d, s: self.start_chassis_continuous_drive(d, s, hold_mode=True)
        )
        w.chassis_drive_mode_changed.connect(self._on_chassis_drive_mode_changed)
        w.chassis_distance_move_requested.connect(self.start_chassis_distance_move)
        w.chassis_zero_odom_requested.connect(self.zero_chassis_odom)

        w.zero_force_requested.connect(self.zero_force)
        w.zero_torque_requested.connect(self.zero_torque)
        w.zero_all_requested.connect(self.zero_all)
        w.overload_protection_toggled.connect(self.protection.set_enabled)
        w.overload_limits_changed.connect(self.protection.set_limits)
        w.park_interlock_toggled.connect(self._set_park_interlock)
        w.global_emergency_stop_requested.connect(self.global_emergency_stop)

        w.pen_up_distance_requested.connect(lambda s, d: self._send_pen_motion("pen_up_dist", s, d))
        w.pen_down_distance_requested.connect(lambda s, d: self._send_pen_motion("pen_down_dist", s, d))
        w.pen_up_sustain_requested.connect(lambda s: self._send_pen_motion("pen_up_sustain", s))
        w.pen_down_sustain_requested.connect(lambda s: self._send_pen_motion("pen_down_sustain", s))
        w.pen_stop_requested.connect(self._stop_pen_only)
        w.pen_home_requested.connect(lambda s: self._send_pen_motion("pen_home", s))
        w.pen_zero_position_requested.connect(lambda: self._send_pen_cmd("pen_zero_pos"))
        if hasattr(w, "pen_drive_config_changed"):
            w.pen_drive_config_changed.connect(self._on_pen_drive_config_changed)
        w.pen_acq_toggled.connect(self._set_pen_acq)
        w.pen_reset_curve_requested.connect(w.reset_pen_curve)
        w.pen_save_requested.connect(self.save_pen_data)

        w.cut_cw_distance_requested.connect(lambda s, a: self._send_pen_motion("cut_cw_dist", s, a))
        w.cut_ccw_distance_requested.connect(lambda s, a: self._send_pen_motion("cut_ccw_dist", s, a))
        w.cut_cw_sustain_requested.connect(lambda s: self._send_pen_motion("cut_cw_sustain", s))
        w.cut_ccw_sustain_requested.connect(lambda s: self._send_pen_motion("cut_ccw_sustain", s))
        w.cut_stop_requested.connect(self._stop_cut_only)
        w.cut_home_requested.connect(lambda s: self._send_pen_motion("cut_home", s))
        w.cut_zero_position_requested.connect(lambda: self._send_pen_cmd("cut_zero_pos"))
        w.cut_acq_toggled.connect(self._set_cut_acq)
        w.cut_reset_curve_requested.connect(w.reset_cut_curve)
        w.cut_save_requested.connect(self.save_cut_data)

        w.sensor_reset_curve_requested.connect(w.reset_sensor_curve)

        w.vision_start_stop_requested.connect(self.toggle_vision)
        w.vision_select_roi_requested.connect(
            lambda: self.window.statusBar().showMessage(
                "请在分割测量画面拖动框选地面/桌面支撑基准区域（勿框石块或墙面）", 4000
            )
        )
        w.vision_auto_roi_requested.connect(lambda: self.vision_controller.set_reference_roi(None))
        w.vision_roi_selected.connect(self.vision_controller.set_reference_roi)
        w.vision_save_requested.connect(self.save_vision_sample)
        w.vision_extrinsics_loaded.connect(lambda data: self._apply_extrinsics_to_chassis(data, log_msg=True))
        w.vision_extrinsics_error.connect(self._on_pen_error)
        w.vision_detect_board_requested.connect(self.detect_vision_calibration_board)
        w.vision_target_point_clicked.connect(lambda u, v: self.select_vision_target_pixel(u, v))
        w.vision_target_cleared.connect(self.clear_vision_target)
        w.vision_rock_row_selected.connect(self.select_vision_rock_target)
        w.vision_apply_target_displacement_requested.connect(self.apply_vision_target_displacement)
        w.vision_move_to_target_requested.connect(self.move_chassis_to_vision_target)

        vc = self.vision_controller
        vp = w.vision_panel
        vc.running_changed.connect(self._on_vision_running_changed)
        vc.status_changed.connect(self._on_vision_status)
        vc.device_info_changed.connect(lambda info: self.window.append_log(f"视觉设备：{info}"))
        vc.telemetry_changed.connect(vp.set_telemetry_text)
        vc.reference_changed.connect(vp.set_reference_text)
        vc.rgb_frame_ready.connect(vp.rgb_view.set_frame)
        vc.result_frame_ready.connect(self._on_vision_result_frame)
        vc.sample_saved.connect(self._on_vision_sample_saved)
        vc.sample_save_completed.connect(self._on_vision_sample_save_completed)
        vc.closed_idle.connect(self._finish_pending_close)

    def attach_experiment_recorder(self, recorder: ExperimentRecorder | None) -> None:
        """挂接可选多源异步试验记录器（不阻塞 50 Hz 控制与采样线程）。"""
        self.experiment_recorder = recorder

    def start_experiment_recording(
        self,
        batch_id: str,
        run_id: str,
        *,
        point_idx: int = 1,
        attempt_idx: int = 1,
        **kwargs,
    ) -> ExperimentRecorder:
        """停止旧记录器并启动新的整车试验同步归档会话。"""
        self.stop_experiment_recording()
        force_lim, torque_lim = self.protection.get_limits()
        calib_path = kwargs.pop("calib_yaml", None) or self.window.vision_panel.get_extrinsics_path()
        kwargs.setdefault("force_limit_n", force_lim)
        kwargs.setdefault("torque_limit_nm", torque_lim)
        rec = ExperimentRecorder(
            batch_id,
            run_id,
            point_idx=point_idx,
            attempt_idx=attempt_idx,
            calib_yaml=str(calib_path or ""),
            **kwargs,
        )
        self.experiment_recorder = rec
        return rec

    def stop_experiment_recording(self, timeout: float = 5.0) -> None:
        """排空队列并关闭当前试验记录器。"""
        rec = self.experiment_recorder
        self.experiment_recorder = None
        if rec is not None:
            rec.close(timeout=timeout)

    def refresh_ports(self) -> None:
        ports = list(serial.tools.list_ports.comports())
        ranked = rank_and_format_ports(ports)
        self._port_hwids = {dev.upper(): rec.hwid for dev, _, rec in ranked}
        entries = [(dev, label) for dev, label, _ in ranked]
        last_c_port, last_c_hwid, last_p_port, last_p_hwid = self.window.get_saved_ports()
        last_s_port, last_s_hwid = self.window.get_saved_sensor_port()
        preferred_chassis = choose_chassis_port(
            ports, last_port=last_c_port, last_hwid=last_c_hwid
        )
        preferred_pen = choose_pen_port(
            ports,
            exclude_port=preferred_chassis or "",
            last_port=last_p_port,
            last_hwid=last_p_hwid,
        )
        preferred_sensor = choose_sensor_port(
            ports,
            exclude_ports=[p for p in (preferred_chassis, preferred_pen) if p],
            last_port=last_s_port,
            last_hwid=last_s_hwid,
        )
        self.window.set_serial_ports(
            entries,
            preferred_chassis=preferred_chassis,
            preferred_pen=preferred_pen,
            preferred_sensor=preferred_sensor,
        )

    def _on_chassis_port_selected(self, port: str) -> None:
        if port:
            self.window.save_chassis_port(port, self._port_hwids.get(port.upper(), ""))

    def _on_pen_port_selected(self, port: str) -> None:
        if port:
            self.window.save_pen_port(port, self._port_hwids.get(port.upper(), ""))

    def _on_sensor_port_selected(self, port: str) -> None:
        if port:
            self.window.save_sensor_port(port, self._port_hwids.get(port.upper(), ""))

    def _on_sensor_mode_changed(self, mode: str) -> None:
        baud = getattr(SensorCommunication, "BAUDRATE", 19200)
        label = f"RS485 串口 ({baud} 8N1)" if mode == SENSOR_MODE_RS485 else "USB-4716 采集卡"
        self.window.statusBar().showMessage(f"传感器连接方式已切换为：{label}", 2500)

    def _port_conflict(self, port: str, other_port: str | None) -> bool:
        return bool(other_port and port.strip().upper() == other_port.strip().upper())

    def _active_rs485_sensor_port(self) -> str | None:
        if self.sensor_worker is not None and self.sensor_worker.mode == SENSOR_MODE_RS485:
            return self.sensor_worker.port
        return None

    def connect_chassis(self, port: str) -> None:
        if self.chassis_worker is not None:
            return
        if self.pen_motor_worker is not None and self._port_conflict(port, self.pen_motor_worker.port):
            self.window.set_chassis_connected(False)
            msg = f"串口冲突：{port} 已被贯入/剪切机构占用，请选择独立底盘串口。"
            self.window.append_log(msg)
            self.window.statusBar().showMessage(msg, 4500)
            return
        if self._port_conflict(port, self._active_rs485_sensor_port()):
            self.window.set_chassis_connected(False)
            msg = f"串口冲突：{port} 已被 RS485 传感器占用，请选择独立底盘串口。"
            self.window.append_log(msg)
            self.window.statusBar().showMessage(msg, 4500)
            return
        try:
            ports = list(serial.tools.list_ports.comports())
            if sum(p.device.upper() == port.upper() for p in ports) != 1:
                raise ValueError("串口消失或名称重复，请在设备管理器处理后刷新。")
        except Exception as exc:
            self.window.set_chassis_connected(False)
            self.window.append_log(str(exc))
            self.window.statusBar().showMessage(str(exc), 4500)
            return

        self._chassis_error = ""
        worker = ChassisSerialWorker(port, self, odom_scale=self._chassis_odom_scale)
        worker.opened.connect(self._on_chassis_opened)
        worker.update.connect(self._on_chassis_update)
        worker.error.connect(self._on_chassis_error)
        worker.distance_move_finished.connect(self._on_chassis_distance_move_finished)
        worker.finished.connect(self._on_chassis_finished)
        self.chassis_worker = worker
        worker.start()

    def disconnect_chassis(self) -> None:
        if self.chassis_worker is None or self.chassis_worker.session.closing:
            return
        self.chassis_worker.cancel_all_auto_motion("断开底盘连接，停止底盘运动", emit_signal=False)
        self.window.clear_chassis_linear_hold()
        self.window.steering_wheel.reset_center(emit_release=False)
        self.window.set_active_chassis_button(None)
        self._steering_hold_expired = False
        self.chassis_worker.session.shutdown()
        self.window._find_child("chassisConnectBtn").setEnabled(False)
        self.window.statusBar().showMessage("正在发送底盘零速帧，随后断开…", 2500)

    def _on_chassis_opened(self) -> None:
        if self.chassis_worker is None or self.chassis_worker.session.closing:
            return
        self.chassis_worker.session.set_enabled(True)
        self.window.save_chassis_port(
            self.chassis_worker.port,
            self._port_hwids.get(self.chassis_worker.port.upper(), ""),
        )
        self.window.set_chassis_connected(True)
        self.window.append_log(
            f"底盘串口已打开：{self.chassis_worker.port} · 可按住方向按钮试控，同口被动接收 SDO 监测。"
        )
        self.window.statusBar().showMessage(f"底盘串口 {self.chassis_worker.port} 已连接", 3500)

    def _on_chassis_error(self, message: str) -> None:
        self._chassis_error = message
        self.window.append_log(message)
        self.window.statusBar().showMessage(message, 5000)

    def _on_chassis_update(self, state: dict) -> None:
        self._latest_chassis_state = dict(state or {})
        rec = self.experiment_recorder
        if rec is not None:
            rec.record_chassis_snapshot(state)
        self.window.update_chassis_state(state)

    def _on_chassis_finished(self) -> None:
        old = self.chassis_worker
        self.chassis_worker = None
        self.window.set_active_chassis_button(None)
        self.window.set_chassis_connected(False)
        self.window.clear_chassis_readouts()
        if not self._chassis_error:
            self.window.append_log("底盘串口已断开 · 请观察实车确认已停止。")
        if old is not None:
            old.deleteLater()
        self._finish_pending_close()

    def connect_pen_motor(self, port: str) -> None:
        if self.pen_motor_worker is not None:
            return
        if self.chassis_worker is not None and self._port_conflict(port, self.chassis_worker.port):
            self.window.set_pen_motor_connected(False)
            msg = f"串口冲突：{port} 已被底盘占用，请选择独立 RS485 串口。"
            self.window.append_log(msg)
            self.window.statusBar().showMessage(msg, 4500)
            return
        if self._port_conflict(port, self._active_rs485_sensor_port()):
            self.window.set_pen_motor_connected(False)
            msg = f"串口冲突：{port} 已被 RS485 传感器占用，请选择独立机构串口。"
            self.window.append_log(msg)
            self.window.statusBar().showMessage(msg, 4500)
            return
        drive_cfg = (
            self.window.get_pen_drive_config()
            if hasattr(self.window, "get_pen_drive_config")
            else None
        )
        worker = PenMotorWorker(
            port,
            self,
            pen_drive_config=drive_cfg,
            recorder_getter=lambda: self.experiment_recorder,
        )
        worker.connected.connect(self._on_pen_motor_connected)
        worker.disconnected.connect(self._on_pen_motor_disconnected)
        worker.encoders_ready.connect(self._on_encoders_ready)
        worker.command_done.connect(lambda msg: self.window.statusBar().showMessage(msg, 2500))
        worker.error_occurred.connect(self._on_pen_error)
        self.pen_motor_worker = worker
        worker.start()

    def disconnect_pen_motor(self) -> None:
        if self.pen_motor_worker is not None:
            self._pen_motion_active = False
            self.pen_motor_worker.stop()

    def _on_pen_motor_connected(self, port: str) -> None:
        self.window.save_pen_port(port, self._port_hwids.get(port.upper(), ""))
        self.window.set_pen_motor_connected(True)
        self.window.append_log(f"机构 RS485 串口已连接：{port} (Slave 1 贯入 / Slave 2 剪切)")
        self.window.statusBar().showMessage(f"机构串口 {port} 已连接", 3500)

    def _on_pen_motor_disconnected(self) -> None:
        old = self.pen_motor_worker
        self.pen_motor_worker = None
        self._pen_motion_active = False
        self.window.set_pen_motor_connected(False)
        self.window.clear_pen_readouts()
        if old is not None:
            old.deleteLater()
        self._finish_pending_close()

    def connect_sensor(self, port: str | None = None, mode: str | None = None) -> None:
        if self.sensor_worker is not None:
            return
        active_mode = (
            SENSOR_MODE_RS485
            if str(mode or self.window.selected_sensor_mode()).lower() == SENSOR_MODE_RS485
            else SENSOR_MODE_DAQ
        )
        target_port = ""
        if active_mode == SENSOR_MODE_RS485:
            target_port = (
                port if port is not None else self.window.selected_sensor_port()
            ).strip()
            if not target_port:
                self.window.set_sensor_connected(False)
                msg = "请先选择有效的传感器 RS485 串口。"
                self.window.append_log(msg)
                self.window.statusBar().showMessage(msg, 3500)
                return
            if self.chassis_worker is not None and self._port_conflict(
                target_port, self.chassis_worker.port
            ):
                self.window.set_sensor_connected(False)
                msg = f"串口冲突：{target_port} 已被底盘占用，请选择独立传感器串口。"
                self.window.append_log(msg)
                self.window.statusBar().showMessage(msg, 4500)
                return
            if self.pen_motor_worker is not None and self._port_conflict(
                target_port, self.pen_motor_worker.port
            ):
                self.window.set_sensor_connected(False)
                msg = f"串口冲突：{target_port} 已被贯入/剪切机构占用（19200 8E1），请选择独立传感器串口。"
                self.window.append_log(msg)
                self.window.statusBar().showMessage(msg, 4500)
                return
        self.protection.reset_latches()
        worker = DaqSensorWorker(
            self.protection,
            self,
            mode=active_mode,
            port=target_port,
            recorder_getter=lambda: self.experiment_recorder,
        )
        worker.connected.connect(self._on_sensor_connected)
        worker.disconnected.connect(self._on_sensor_disconnected)
        worker.data_ready.connect(self._on_sensor_data_ready)
        worker.error_occurred.connect(self._on_pen_error)
        self.sensor_worker = worker
        worker.start()

    def disconnect_sensor(self) -> None:
        if self.sensor_worker is not None:
            self.sensor_worker.stop()

    def _on_sensor_connected(self, desc: str) -> None:
        if self.sensor_worker is not None and self.sensor_worker.mode == SENSOR_MODE_RS485:
            self.window.save_sensor_port(
                self.sensor_worker.port,
                self._port_hwids.get(self.sensor_worker.port.upper(), ""),
            )
        self.window.set_sensor_connected(True)
        self.window.append_log(f"采集设备已连接：{desc}")
        self.window.statusBar().showMessage(f"采集设备已连接：{desc}", 3500)

    def _on_sensor_disconnected(self) -> None:
        old = self.sensor_worker
        self.sensor_worker = None
        self.window.set_sensor_connected(False)
        self.window.clear_sensor_readouts()
        if old is not None:
            old.deleteLater()
        self._finish_pending_close()

    def _on_pen_error(self, message: str) -> None:
        self.window.append_log(message)
        self.window.statusBar().showMessage(message, 4500)

    def connect_imu(self, *, backend_factory=None) -> None:
        if self.imu_worker is not None:
            return
        worker = D455fImuWorker(parent=self, backend_factory=backend_factory)
        worker.connected.connect(self._on_imu_connected)
        worker.disconnected.connect(self._on_imu_disconnected)
        worker.imu_ready.connect(self._on_imu_ready)
        worker.error_occurred.connect(self._on_pen_error)
        self.imu_worker = worker
        worker.start()

    def disconnect_imu(self) -> None:
        if self.imu_worker is not None:
            self.imu_worker.request_stop()

    def _on_imu_connected(self, desc: str) -> None:
        self.window.set_imu_connected(True)
        self.window.append_log(f"D455F IMU 已连接：{desc}")
        self.window.statusBar().showMessage(f"D455F IMU 已连接：{desc}", 3500)

    def _on_imu_ready(self, data: dict) -> None:
        self._latest_imu_data = dict(data)
        rec = self.experiment_recorder
        if rec is not None:
            rec.record_imu_dict(data, valid=True)
        self.window.update_imu_readouts(data)

    def _on_imu_disconnected(self) -> None:
        old = self.imu_worker
        self.imu_worker = None
        self._latest_imu_data = None
        self.window.set_imu_connected(False)
        self.window.clear_imu_readouts()
        if old is not None:
            old.deleteLater()
        self._finish_pending_close()

    def connect_all(self) -> None:
        c_port = self.window.selected_chassis_port()
        p_port = self.window.selected_pen_port()
        s_mode = self.window.selected_sensor_mode()
        s_port = self.window.selected_sensor_port() if s_mode == SENSOR_MODE_RS485 else ""
        if c_port and p_port and self._port_conflict(c_port, p_port):
            msg = f"串口冲突：底盘与机构不能共用 {c_port}，请分别指定串口后再一键全连。"
            self.window.append_log(msg)
            self.window.statusBar().showMessage(msg, 4500)
            return
        if s_port and ((c_port and self._port_conflict(s_port, c_port)) or (p_port and self._port_conflict(s_port, p_port))):
            msg = f"串口冲突：RS485 传感器串口 {s_port} 与底盘或机构重复，请分别指定串口后再全连。"
            self.window.append_log(msg)
            self.window.statusBar().showMessage(msg, 4500)
            return
        if c_port:
            self.connect_chassis(c_port)
        if p_port:
            self.connect_pen_motor(p_port)
        self.connect_sensor()

    def disconnect_all(self) -> None:
        self.disconnect_chassis()
        self.disconnect_pen_motor()
        self.disconnect_sensor()

    def is_pen_operation_active(self) -> bool:
        return bool(self._pen_acq_active or self._cut_acq_active or self._pen_motion_active)

    def _set_park_interlock(self, enabled: bool) -> None:
        self._park_interlock_enabled = bool(enabled)
        msg = "作业驻车联锁已开启" if enabled else "作业驻车联锁已关闭（允许贯入作业期间试动车辆）"
        self.window.append_log(msg)
        self.window.statusBar().showMessage(msg, 3000)

    def _check_chassis_motion_allowed(
        self, action_desc: str, *, notify_unconnected: bool = False
    ) -> bool:
        if self.chassis_worker is None:
            if notify_unconnected:
                self.window.statusBar().showMessage("请先连接底盘串口", 3000)
            return False
        if self._park_interlock_enabled and self.is_pen_operation_active():
            msg = f"贯入/剪切作业中，驻车联锁已阻止{action_desc}（请先停止作业或关闭驻车联锁）"
            self.window.append_log(msg)
            self.window.statusBar().showMessage(msg, 4000)
            return False
        return True

    def start_chassis_motion(self, vx: float, wz: float, duration: float, button) -> None:
        del wz  # Pure-X linear mode: rotation disabled
        if not self._check_chassis_motion_allowed("车辆移动"):
            return
        assert self.chassis_worker is not None
        self.window.steering_wheel.reset_center(emit_release=False)
        if (
            self.chassis_worker.is_distance_move_active()
            or self.chassis_worker.is_continuous_drive_active()
        ):
            self.chassis_worker.cancel_all_auto_motion(
                "手动按钮接管，已停止底盘自动直行", emit_signal=False
            )
        if self.chassis_worker.session.start(float(vx), 0.0, duration):
            self.window.set_active_chassis_button(button)
            self.window.append_log(
                f"底盘控制 {button.text()} · Vx={float(vx) * 1000.0:+.1f} mm/s (Wz=0)"
            )

    def start_chassis_steering(self, vx: float, wz: float, duration: float) -> None:
        self._steering_hold_expired = False
        if not self._check_chassis_motion_allowed("方向盘移动"):
            self.window.steering_wheel.reset_center(emit_release=False)
            return
        assert self.chassis_worker is not None
        if (
            self.chassis_worker.is_distance_move_active()
            or self.chassis_worker.is_continuous_drive_active()
        ):
            self.chassis_worker.cancel_all_auto_motion(
                "方向盘接管，已停止底盘自动直行", emit_signal=False
            )
        if (float(vx), float(wz)) == (0.0, 0.0):
            self.window.set_active_chassis_button(None)
            return
        if self.chassis_worker.session.start(float(vx), float(wz), duration):
            self.window.set_active_chassis_button(None)
            self.window.append_log(
                f"方向盘控制启动 · Vx={float(vx) * 1000.0:+.1f} mm/s, Wz={float(wz):+.3f} rad/s"
            )
            self._on_chassis_update(self.chassis_worker.build_snapshot())

    def update_chassis_steering(self, vx: float, wz: float, duration: float) -> None:
        if self.chassis_worker is None:
            return
        if self._park_interlock_enabled and self.is_pen_operation_active():
            self.stop_chassis_motion("贯入/剪切作业激活，驻车联锁停止方向盘运动")
            return
        if self._steering_hold_expired:
            return
        if (
            self.chassis_worker.is_distance_move_active()
            or self.chassis_worker.is_continuous_drive_active()
        ):
            self.chassis_worker.cancel_all_auto_motion(
                "方向盘接管，已停止底盘自动直行", emit_signal=False
            )
        if (float(vx), float(wz)) == (0.0, 0.0):
            self.chassis_worker.session.update_target(0.0, 0.0, duration=None)
            return
        if self.chassis_worker.session.update_target(float(vx), float(wz), duration=duration):
            return
        with self.chassis_worker.session.lock:
            can_move = self.chassis_worker.session.enabled and not self.chassis_worker.session.closing
        if can_move:
            self._steering_hold_expired = True
            self.window.steering_wheel.reset_center(emit_release=False)
            msg = "方向盘单次按住超时已自动归零停稳；如需继续请松开后重新拖拽。"
            self.window.append_log(msg)
            self.window.statusBar().showMessage(msg, 3500)

    def start_chassis_continuous_drive(
        self,
        direction: int,
        speed_mm_s: float | None = None,
        *,
        hold_mode: bool = False,
    ) -> bool:
        action_desc = "车辆长按直行" if hold_mode else "车辆持续直行"
        if not self._check_chassis_motion_allowed(action_desc, notify_unconnected=True):
            self.window.clear_chassis_linear_hold()
            return False
        assert self.chassis_worker is not None
        self.window.steering_wheel.reset_center(emit_release=False)
        self.window.set_active_chassis_button(None)
        eff_speed = (
            float(speed_mm_s)
            if speed_mm_s is not None
            else self.window.get_chassis_speed_mm_s()
        )
        ok, msg = self.chassis_worker.start_continuous_drive(
            int(direction), eff_speed, hold_mode=hold_mode
        )
        if not ok:
            self.window.clear_chassis_linear_hold()
        self.window.append_log(msg)
        self.window.statusBar().showMessage(msg, 3500 if ok else 4000)
        self._on_chassis_update(self.chassis_worker.build_snapshot())
        return ok

    def _on_chassis_drive_mode_changed(self, mode: str) -> None:
        if self.chassis_worker is not None and self.chassis_worker.is_continuous_drive_active():
            self.stop_chassis_motion("切换底盘持续/长按模式，已自动停止底盘")
        msg = (
            "底盘持续按钮已切换为：长按运行（松开即停）"
            if mode == "hold"
            else "底盘持续按钮已切换为：点击持续（点停止停机）"
        )
        self.window.append_log(msg)
        self.window.statusBar().showMessage(msg, 3000)

    def start_chassis_distance_move(
        self,
        distance_mm: float,
        speed_mm_s: float | None = None,
        *,
        source: str = "手动定距",
    ) -> bool:
        if not self._check_chassis_motion_allowed("车辆定距移动", notify_unconnected=True):
            return False
        assert self.chassis_worker is not None
        self.window.steering_wheel.reset_center(emit_release=False)
        self.window.set_active_chassis_button(None)
        eff_speed = (
            float(speed_mm_s)
            if speed_mm_s is not None
            else self.window.get_chassis_speed_mm_s()
        )
        ok, msg = self.chassis_worker.start_distance_move(
            float(distance_mm), eff_speed, source=source
        )
        rec = self.experiment_recorder
        if rec is not None:
            rec.record_event(
                "chassis_distance_move_start",
                {
                    "accepted": bool(ok),
                    "distance_mm": float(distance_mm),
                    "speed_mm_s": float(eff_speed),
                    "source": source,
                    "message": msg,
                },
            )
        self.window.append_log(msg)
        self.window.statusBar().showMessage(msg, 4000)
        self._on_chassis_update(self.chassis_worker.build_snapshot())
        return ok

    def zero_chassis_odom(self) -> None:
        if self.chassis_worker is None:
            self.window.statusBar().showMessage("底盘串口未连接", 2500)
            return
        ok, msg = self.chassis_worker.zero_odom()
        self.window.append_log(msg)
        self.window.statusBar().showMessage(msg, 3000 if ok else 4000)
        self._on_chassis_update(self.chassis_worker.build_snapshot())

    def _on_chassis_distance_move_finished(
        self, ok: bool, message: str, summary: dict
    ) -> None:
        rec = self.experiment_recorder
        if rec is not None:
            rec.record_event(
                "chassis_distance_move_finished",
                {"ok": bool(ok), "message": message, "summary": dict(summary or {})},
            )
        del summary
        self.window.append_log(message)
        self.window.statusBar().showMessage(message, 4000 if ok else 5000)
        if self.chassis_worker is not None:
            self._on_chassis_update(self.chassis_worker.build_snapshot())

    def heartbeat_chassis_motion(self) -> None:
        if self.chassis_worker is not None:
            self.chassis_worker.session.heartbeat()
            self.chassis_worker.refresh_continuous_hold_lease()

    def stop_chassis_motion(self, reason: str) -> None:
        self.window.set_active_chassis_button(None)
        self.window.clear_chassis_linear_hold()
        self.window.steering_wheel.reset_center(emit_release=False)
        self._steering_hold_expired = False
        if self.chassis_worker is not None:
            self.chassis_worker.cancel_all_auto_motion(reason, emit_signal=False)
            self.window.append_log(reason)
            self.window.statusBar().showMessage(reason, 3000)
            self._on_chassis_update(self.chassis_worker.build_snapshot())

    def _on_pen_drive_config_changed(self, cfg: dict) -> None:
        if self.pen_motor_worker is not None:
            self.pen_motor_worker.submit("pen_set_drive_config", dict(cfg))

    def _send_pen_cmd(self, command: str, *args, urgent: bool = False) -> bool:
        if self.pen_motor_worker is None:
            self.window.statusBar().showMessage("机构串口未连接", 2500)
            return False
        self.pen_motor_worker.submit(command, *args, urgent=urgent)
        return True

    def _send_pen_motion(self, command: str, *args) -> None:
        if (
            command in {
                "pen_up_dist",
                "pen_down_dist",
                "pen_up_sustain",
                "pen_down_sustain",
                "pen_home",
            }
            and args
        ):
            speed_mm_s = float(args[0])
            if speed_mm_s > PenetrationMotorController.RECOMMENDED_MAX_SPEED_MM_S:
                cfg = (
                    self.window.get_pen_drive_config()
                    if hasattr(self.window, "get_pen_drive_config")
                    else {}
                )
                subdiv = int(cfg.get("subdivision", PenetrationMotorController.DEFAULT_SUBDIVISION))
                rpm = PenetrationMotorController.mm_s_to_rpm(speed_mm_s)
                khz = speed_mm_s * PenetrationMotorController.REVS_PER_MM * subdiv / 1000.0
                self.window.append_log(
                    f"高速提示：贯入速度 {speed_mm_s:.2f} mm/s ({rpm} rpm, {khz:.1f} kHz) > "
                    f"{PenetrationMotorController.RECOMMENDED_MAX_SPEED_MM_S:.1f} mm/s，"
                    f"当前参数 {cfg.get('current_ma', PenetrationMotorController.DEFAULT_CURRENT_MA)}mA / "
                    f"细分{subdiv} / 起速{cfg.get('start_speed', PenetrationMotorController.DEFAULT_START_SPEED)} / "
                    f"加减速{cfg.get('acc_time', PenetrationMotorController.DEFAULT_ACC_TIME)}/"
                    f"{cfg.get('dec_time', PenetrationMotorController.DEFAULT_DEC_TIME)}；"
                    "若易卡顿跳步可先在“驱动调优”中降低细分或拉长加速时间。"
                )
        if self._send_pen_cmd(command, *args):
            self._pen_motion_active = True
            self._enforce_park_interlock_on_pen_start("机构运动")
        elif command.startswith("pen_"):
            self.window.clear_sustain_hold_state("pen")
        elif command.startswith("cut_"):
            self.window.clear_sustain_hold_state("cut")

    def _stop_pen_only(self) -> None:
        self._pen_motion_active = False
        self._send_pen_cmd("pen_stop", urgent=True)

    def _stop_cut_only(self) -> None:
        self._pen_motion_active = False
        self._send_pen_cmd("cut_stop", urgent=True)

    def _enforce_park_interlock_on_pen_start(self, source_desc: str) -> None:
        if not self._park_interlock_enabled or self.chassis_worker is None:
            return
        snap = self.chassis_worker.build_snapshot()
        is_moving = (
            bool(snap.get("moving", False))
            or self.chassis_worker.is_distance_move_active()
            or self.chassis_worker.is_continuous_drive_active()
        )
        if is_moving:
            self.stop_chassis_motion(f"{source_desc}触发作业驻车联锁，已自动停止底盘")

    def global_emergency_stop(self) -> None:
        self.window.set_active_chassis_button(None)
        self.window.clear_chassis_linear_hold()
        self.window.clear_sustain_hold_state("all")
        self.window.steering_wheel.reset_center(emit_release=False)
        self._steering_hold_expired = False
        if self.chassis_worker is not None:
            self.chassis_worker.cancel_all_auto_motion("全局急停：已请求底盘停止", emit_signal=False)
            self._on_chassis_update(self.chassis_worker.build_snapshot())
        self._pen_motion_active = False
        self._set_pen_acq(False)
        self._set_cut_acq(False)
        self.window.set_pen_acq_checked(False)
        self.window.set_cut_acq_checked(False)
        if self.pen_motor_worker is not None:
            self.pen_motor_worker.submit("emergency_all", urgent=True)
        rec = self.experiment_recorder
        if rec is not None:
            rec.record_event("global_emergency_stop", {"triggered": True})
        self.window.append_log("全局急停已触发：底盘零速停止 + 贯入/剪切急停 + 停止采集。")
        self.window.statusBar().showMessage("全局急停已下发！请观察实车与贯入仪确认停止", 5000)

    def _on_overload_stop(self, target: str) -> None:
        self._pen_motion_active = False
        if self.pen_motor_worker is not None:
            cmd = "pen_stop" if target == "pen" else "cut_stop"
            self.pen_motor_worker.submit(cmd, urgent=True)

    def _on_overload_tripped(self, target: str, axis_name: str, value: float, limit: float) -> None:
        self.window.clear_sustain_hold_state(target)
        if target == "pen":
            self._set_pen_acq(False)
            self.window.set_pen_acq_checked(False)
        else:
            self._set_cut_acq(False)
            self.window.set_cut_acq_checked(False)
        msg = f"超限保护触发：{axis_name}={value:.3f} 超过上限 {limit:.3f}，已下发急停"
        rec = self.experiment_recorder
        if rec is not None:
            rec.record_event(
                "overload_tripped",
                {
                    "target": target,
                    "axis": axis_name,
                    "value": float(value),
                    "limit": float(limit),
                    "pen_mm": self._latest_pen_mm if self._latest_pen_fresh else None,
                    "cut_deg": self._latest_cut_deg if self._latest_cut_fresh else None,
                },
            )
        self.window.append_log(msg)
        self.window.statusBar().showMessage(msg, 6000)

    def zero_force(self) -> None:
        if self.sensor_worker is None:
            self.window.statusBar().showMessage("传感器未连接", 2500)
            return
        self.sensor_worker.zero_force()
        self.window.statusBar().showMessage("拉压力通道已独立清零", 2500)

    def zero_torque(self) -> None:
        if self.sensor_worker is None:
            self.window.statusBar().showMessage("传感器未连接", 2500)
            return
        self.sensor_worker.zero_torque()
        self.window.statusBar().showMessage("扭矩通道已独立清零", 2500)

    def zero_all(self) -> None:
        if self.sensor_worker is None:
            self.window.statusBar().showMessage("传感器未连接", 2500)
            return
        self.sensor_worker.zero_all()
        self.window.statusBar().showMessage("拉压力与扭矩已全部清零", 2500)

    def _set_pen_acq(self, active: bool) -> None:
        self._pen_acq_active = bool(active)
        rec = self.experiment_recorder
        if rec is not None:
            rec.record_event("pen_acq_toggled", {"active": self._pen_acq_active})
        if active:
            self._pen_acq_start = time.monotonic()
            self._enforce_park_interlock_on_pen_start("贯入采集")

    def _set_cut_acq(self, active: bool) -> None:
        self._cut_acq_active = bool(active)
        rec = self.experiment_recorder
        if rec is not None:
            rec.record_event("cut_acq_toggled", {"active": self._cut_acq_active})
        if active:
            self._cut_acq_start = time.monotonic()
            self._enforce_park_interlock_on_pen_start("剪切采集")

    def _on_encoders_ready(self, pen_mm, cut_deg) -> None:
        self._latest_pen_fresh = pen_mm is not None
        self._latest_cut_fresh = cut_deg is not None
        if pen_mm is not None:
            self._latest_pen_mm = float(pen_mm)
        if cut_deg is not None:
            self._latest_cut_deg = float(cut_deg)
        rec = self.experiment_recorder
        if rec is not None and (
            self.pen_motor_worker is None or not self.pen_motor_worker.isRunning()
        ):
            rec.record_axes(
                pen_mm,
                cut_deg,
                pen_fresh=(pen_mm is not None),
                cut_fresh=(cut_deg is not None),
            )
        self.window.update_pen_readouts(pen_mm, cut_deg)

    def _on_sensor_data_ready(self, force_n: float, torque_nm: float) -> None:
        self._latest_force_n = float(force_n)
        self._latest_torque_nm = float(torque_nm)
        self._peak_abs_force_n = max(self._peak_abs_force_n, abs(float(force_n)))
        self._peak_abs_torque_nm = max(self._peak_abs_torque_nm, abs(float(torque_nm)))
        rec = self.experiment_recorder
        if rec is not None and (
            self.sensor_worker is None or not self.sensor_worker.isRunning()
        ):
            rec.record_sensor(
                force_n,
                torque_nm,
                force_zeroed_n=force_n,
                torque_zeroed_nm=torque_nm,
                overload_tripped=self.protection.is_tripped(),
                valid=True,
            )
        self.window.update_sensor_readouts(force_n, torque_nm)
        self.window.append_sensor_sample(force_n, torque_nm)
        now = time.monotonic()
        if self._pen_acq_active:
            self.window.append_pen_point(
                self._latest_pen_mm, force_n, (now - self._pen_acq_start) * 1000.0
            )
        if self._cut_acq_active:
            self.window.append_cut_point(
                self._latest_cut_deg, torque_nm, (now - self._cut_acq_start) * 1000.0
            )

    def collect_rover_context_snapshot(self) -> dict:
        """汇总 F8 保存时刻的底盘姿态、四轮 SDO 与贯入/剪切力学工况。"""
        chassis_state = self._latest_chassis_state or {}
        telemetry = chassis_state.get("telemetry") or {}
        vel_info = chassis_state.get("chassis_velocity")
        if vel_info is None and (telemetry or chassis_state.get("motor_monitoring")):
            vel_info = resolve_chassis_velocity(
                telemetry or None, chassis_state.get("motor_monitoring")
            )
        sdo_summary = {}
        for wheel_name, row in (chassis_state.get("motor_monitoring") or {}).items():
            fields = {}
            for key in ("POSITION", "VELOCITY", "CURRENT", "VOLTAGE", "TEMPERATURE", "STATUS", "ALARM"):
                item = (row.get("fields") or {}).get(key)
                if item and item.get("valid"):
                    fields[key.lower()] = {
                        "value": item.get("value"),
                        "fresh": bool(item.get("fresh")),
                    }
            sdo_summary[wheel_name] = {
                "node_id": row.get("node_id"),
                "fields": fields,
            }

        return {
            "captured_at": datetime.now().isoformat(timespec="milliseconds"),
            "chassis": {
                "connected": self.chassis_worker is not None,
                "port": self.chassis_worker.port if self.chassis_worker else None,
                "moving": bool(chassis_state.get("moving", False)),
                "target_vx_wz": list(chassis_state.get("target", (0.0, 0.0))),
                "odom_x_mm": (chassis_state.get("odom") or {}).get("x_mm"),
                "odom_source": (chassis_state.get("odom") or {}).get("odom_source"),
                "distance_move": chassis_state.get("distance_move"),
                "continuous_drive": chassis_state.get("continuous_drive"),
                "vx_m_s": vel_info["vx_m_s"] if vel_info is not None else telemetry.get("vx_m_s"),
                "vy_m_s": telemetry.get("vy_m_s"),
                "wz_rad_s": vel_info["wz_rad_s"] if vel_info is not None else telemetry.get("wz_rad_s"),
                "velocity_source": vel_info.get("source") if vel_info is not None else None,
                "stale_wheels": list(vel_info.get("stale_wheels") or ()) if vel_info is not None else [],
                "legacy_vx_m_s": telemetry.get("vx_m_s"),
                "legacy_wz_rad_s": telemetry.get("wz_rad_s"),
                "voltage_v": telemetry.get("voltage_v"),
                "sdo_frames": int(chassis_state.get("sdo_frames", 0) or 0),
                "motors": sdo_summary,
            },
            "penetrometer": {
                "motor_connected": self.pen_motor_worker is not None,
                "motor_port": self.pen_motor_worker.port if self.pen_motor_worker else None,
                "pen_position_mm": self._latest_pen_mm,
                "cut_angle_deg": self._latest_cut_deg,
                "pen_acq_active": self._pen_acq_active,
                "cut_acq_active": self._cut_acq_active,
                "pen_curve_points": len(self.window.get_pen_points()),
                "cut_curve_points": len(self.window.get_cut_points()),
            },
            "sensor": {
                "connected": self.sensor_worker is not None,
                "mode": self.sensor_worker.mode if self.sensor_worker else self.window.selected_sensor_mode(),
                "port": self.sensor_worker.port if self.sensor_worker else self.window.selected_sensor_port(),
                "force_n": self._latest_force_n,
                "torque_nm": self._latest_torque_nm,
                "peak_abs_force_n": self._peak_abs_force_n,
                "peak_abs_torque_nm": self._peak_abs_torque_nm,
            },
            "d455f_imu": {
                "connected": self.imu_worker is not None,
                **(
                    {
                        "accel_m_s2": list(self._latest_imu_data["accel"]),
                        "gyro_rad_s": list(self._latest_imu_data["gyro"]),
                        "pitch_deg": float(self._latest_imu_data["pitch_deg"]),
                        "roll_deg": float(self._latest_imu_data["roll_deg"]),
                        **(
                            {"rel_yaw_deg": float(self._latest_imu_data["rel_yaw_deg"])}
                            if "rel_yaw_deg" in self._latest_imu_data
                            else {}
                        ),
                        "accel_hz": float(self._latest_imu_data.get("accel_hz", 0.0)),
                        "gyro_hz": float(self._latest_imu_data.get("gyro_hz", 0.0)),
                    }
                    if self._latest_imu_data is not None
                    else {}
                ),
            },
            "vision_extrinsics": self._build_extrinsics_snapshot(),
        }

    def _build_extrinsics_snapshot(self) -> dict:
        calib = self.window.vision_panel.get_extrinsics_data()
        if calib is None:
            return {
                "loaded": False,
                "yaml_path": self.window.vision_panel.get_extrinsics_path(),
                "active_target": dict(self._active_vision_target) if self._active_vision_target else None,
            }
        return {
            "loaded": True,
            "yaml_path": calib.get("_yaml_path") or self.window.vision_panel.get_extrinsics_path(),
            "s_ground_mm": calib.get("s_ground_mm"),
            "board_thickness_mm": calib.get("board_thickness_mm"),
            "mount_euler_deg": dict(calib.get("mount_euler_deg") or {}),
            "residual_rms_3d_mm": calib.get("residual_rms_3d_mm"),
            "active_target": dict(self._active_vision_target) if self._active_vision_target else None,
        }

    def _apply_extrinsics_to_chassis(self, calib_data: dict | None, *, log_msg: bool = True) -> None:
        if not calib_data:
            self._chassis_odom_scale = 1.0
            if self.chassis_worker is not None:
                self.chassis_worker.set_odom_scale(1.0)
            return
        slip = float(calib_data.get("odom_slip_scale", 1.0))
        slip_src = str(calib_data.get("odom_slip_scale_source", ""))
        if slip_src in ("odom_vs_optical_regression", "odom_vs_optical_inverted_sign") and 0.5 <= slip <= 2.0:
            self._chassis_odom_scale = slip
            scale_note = f"odom_scale={slip:.4f}"
        else:
            self._chassis_odom_scale = 1.0
            scale_note = f"yaml滑移比 {slip:.4f} 异常，维持里程比例 1.000"
        if self.chassis_worker is not None:
            self.chassis_worker.set_odom_scale(self._chassis_odom_scale)
        if log_msg:
            euler = calib_data.get("mount_euler_deg") or {}
            pitch_deg = float(euler.get("pitch_down_deg", euler.get("pitch_deg", 0.0)))
            path_txt = Path(str(calib_data.get("_yaml_path") or "calib_mount_a.yaml")).name
            self.window.append_log(
                f"D455F 自动加载外参 {path_txt}：Pitch={pitch_deg:.2f}°, "
                f"s_ground={calib_data.get('s_ground_mm', '--')} mm ({scale_note})"
            )

    def _on_vision_result_frame(self, frame) -> None:
        self._latest_vision_frame = frame
        self.window.vision_panel.update_result_frame(frame)

    def _apply_solved_vision_target(
        self, target_sel: dict, calc: dict, *, log_msg: bool = True
    ) -> None:
        self.window.vision_panel.set_target_result(target_sel, calc)
        if not calc.get("valid"):
            self._active_vision_target = None
            msg = f"目标解算无效：{calc.get('reason')}"
            self.window.statusBar().showMessage(msg, 3500)
            return
        dx_mm = float(calc["chassis_displacement_mm"])
        veh = calc["vehicle_xyz_mm"]
        cam = calc["camera_xyz_mm"]
        self._active_vision_target = {
            "label": target_sel.get("label"),
            "kind": target_sel.get("kind"),
            "uv_px": list(target_sel["uv_px"]) if target_sel.get("uv_px") else None,
            "camera_xyz_mm": list(cam),
            "vehicle_xyz_mm": list(veh),
            "chassis_displacement_mm": dx_mm,
            "direction_label": calc.get("direction_label"),
        }
        if log_msg:
            self.window.append_log(
                f"视觉目标 {target_sel.get('label')}：{{V}}=({veh[0]:+.1f}, {veh[1]:+.1f}, {veh[2]:+.1f}) mm · "
                f"建议底盘纵向位移 ΔX={dx_mm:+.1f} mm ({calc.get('direction_label')})"
            )
            self.window.statusBar().showMessage(
                f"目标 {target_sel.get('label')} · ΔX={dx_mm:+.1f} mm", 3500
            )

    def detect_vision_calibration_board(self) -> None:
        frame = self._latest_vision_frame
        if frame is None:
            self.window.statusBar().showMessage("暂无 D455F 图像帧，请先启动识别", 3000)
            return
        calib = self.window.vision_panel.get_extrinsics_data()
        try:
            det = detect_board_on_vision_frame(frame, calib)
        except Exception as exc:
            self._on_pen_error(f"标定板识别失败：{exc}")
            return
        self._latest_board_detection = det
        self.window.vision_panel.set_board_detection(det)
        if not det.get("detected"):
            msg = "当前 D455F 画面未检测到 GP290 (11×8) 标定板"
            self.window.append_log(msg)
            self.window.statusBar().showMessage(msg, 3500)
            return
        if calib is None:
            msg = f"已识别标定板 {det.get('corner_count', 88)} 角点，请先加载外参 YAML 再解算 ΔX"
            self.window.append_log(msg)
            self.window.statusBar().showMessage(msg, 4000)
            return
        ref = calib.get("ref_corner") or {"row": 0, "col": 7}
        try:
            sel, calc = solve_board_corner_on_vision_frame(
                frame,
                det,
                calib,
                int(ref.get("row", 0)),
                int(ref.get("col", 7)),
                probe_z_mm=self._latest_pen_mm,
                chassis_speed_mm_s=self.window.get_chassis_speed_mm_s(),
            )
        except Exception as exc:
            self._on_pen_error(f"标定板基准角点解算失败：{exc}")
            return
        self._apply_solved_vision_target(sel, calc, log_msg=True)

    def select_vision_target_pixel(
        self, u: float, v: float, *, label_prefix: str = ""
    ) -> None:
        frame = self._latest_vision_frame
        if frame is None:
            self.window.statusBar().showMessage("暂无 D455F 图像帧，请先启动识别", 3000)
            return
        calib = self.window.vision_panel.get_extrinsics_data()
        if calib is None:
            self.window.statusBar().showMessage("尚未加载 D455F 外参 YAML，无法解算目标 XYZ", 3500)
            return
        try:
            sel, calc = solve_target_on_vision_frame(
                frame,
                float(u),
                float(v),
                calib,
                detection=self._latest_board_detection,
                probe_z_mm=self._latest_pen_mm,
                chassis_speed_mm_s=self.window.get_chassis_speed_mm_s(),
                label_prefix=label_prefix,
            )
        except Exception as exc:
            self._on_pen_error(f"视觉目标解算失败：{exc}")
            return
        self._apply_solved_vision_target(sel, calc, log_msg=True)

    def select_vision_rock_target(self, row: int) -> None:
        frame = self._latest_vision_frame
        instances = getattr(frame, "instances", None) or [] if frame is not None else []
        if not (0 <= int(row) < len(instances)):
            return
        item = instances[int(row)]
        u = v = None
        masks = getattr(frame, "masks", None)
        if masks is not None and int(row) < len(masks):
            ys, xs = np.nonzero(np.asarray(masks[int(row)], dtype=bool))
            if xs.size > 0:
                u, v = float(xs.mean()), float(ys.mean())
        if u is None and item.get("bbox_xyxy"):
            bbox = item["bbox_xyxy"]
            if len(bbox) == 4:
                u = 0.5 * (float(bbox[0]) + float(bbox[2]))
                v = 0.5 * (float(bbox[1]) + float(bbox[3]))
        if u is None or v is None:
            self.window.statusBar().showMessage(
                f"石块 #{item.get('display_id', row + 1)} 缺少分割像素质心，请直接在分割画面左键点击目标点",
                3500,
            )
            return
        self.select_vision_target_pixel(
            u, v, label_prefix=f"石块#{item.get('display_id', row + 1)}"
        )

    def clear_vision_target(self) -> None:
        self._latest_board_detection = None
        self._active_vision_target = None
        self.window.statusBar().showMessage("已清除视觉目标标记", 2000)

    def apply_vision_target_displacement(self, dx_mm: float) -> None:
        self.window.set_chassis_distance_mm(abs(float(dx_mm)))
        dir_txt = "定距前进 (+X)" if dx_mm >= 0.0 else "定距后退 (-X)"
        msg = f"已将视觉目标位移 {abs(float(dx_mm)):.1f} mm 填入底盘控制框（建议方向：{dir_txt}）"
        self.window.append_log(msg)
        self.window.statusBar().showMessage(msg, 3500)

    def move_chassis_to_vision_target(self, dx_mm: float) -> None:
        self.window.set_chassis_distance_mm(abs(float(dx_mm)))
        self.start_chassis_distance_move(float(dx_mm), source="D455F视觉对位")

    def toggle_vision(self) -> None:
        if self.vision_controller.is_running:
            self.vision_controller.stop_recognition()
        else:
            cfg = self.window.vision_panel.get_config()
            self.vision_controller.start_recognition(cfg)
            if self.vision_controller._session_factory is None and self.imu_worker is None:
                self.connect_imu()

    def save_vision_sample(self) -> None:
        cfg = self.window.vision_panel.get_config()
        rover_ctx = (
            self.collect_rover_context_snapshot() if cfg.get("link_context", True) else None
        )
        self.vision_controller.save_current_group(cfg["output"], rover_context=rover_ctx)

    def _on_vision_running_changed(self, running: bool) -> None:
        fresh = self.vision_controller.has_fresh_frame() if running else False
        if not running:
            self._latest_vision_frame = None
            self._latest_board_detection = None
            self._active_vision_target = None
        self.window.set_vision_running(running, fresh=fresh)
        if not running:
            self._finish_pending_close()

    def _on_vision_status(self, message: str, is_error: bool) -> None:
        if is_error:
            self.window.append_log(message)
        self.window.statusBar().showMessage(message, 4500 if is_error else 3000)

    def _on_vision_sample_saved(self, sample_dir: str, sidecar_path: object) -> None:
        msg = f"视觉样本已保存：{sample_dir}"
        if sidecar_path:
            msg += f"（附车姿/力学快照：{Path(str(sidecar_path)).name}）"
        self.window.append_log(msg)
        self.window.statusBar().showMessage(msg, 5000)

    def _on_vision_sample_save_completed(self, receipt: dict) -> None:
        rec = self.experiment_recorder
        if rec is None or not isinstance(receipt, dict):
            return
        if receipt.get("status") == "saved":
            rec.record_vision_index(
                request_id=str(receipt.get("request_id") or ""),
                sample_id=str(receipt.get("sample_id") or ""),
                sequence=receipt.get("sequence"),
                pair_ok=receipt.get("pair_ok"),
                ref_ok=receipt.get("ref_ok"),
                decision=str(receipt.get("decision") or ""),
                sample_dir=str(receipt.get("sample_dir") or ""),
                sidecar_path=str(receipt.get("sidecar_path") or ""),
            )
        rec.record_event("vision_save_completed", receipt)

    def save_pen_data(self, filepath: str) -> None:
        points = self.window.get_pen_points()
        if not points:
            self.window.statusBar().showMessage("贯入曲线暂无数据可保存", 3000)
            return
        try:
            export_points_xlsx(
                filepath, ["贯入电机位置/mm", "拉压力/n", "时间戳/ms"], points
            )
            self.window.append_log(f"贯入数据已保存：{filepath}")
            self.window.statusBar().showMessage(f"贯入数据已保存: {filepath}", 5000)
        except Exception as exc:
            self.window.statusBar().showMessage(f"保存贯入数据失败: {exc}", 5000)

    def save_cut_data(self, filepath: str) -> None:
        points = self.window.get_cut_points()
        if not points:
            self.window.statusBar().showMessage("剪切曲线暂无数据可保存", 3000)
            return
        try:
            export_points_xlsx(
                filepath, ["剪切电机位置/degree", "扭矩/n*m", "时间戳/ms"], points
            )
            self.window.append_log(f"剪切数据已保存：{filepath}")
            self.window.statusBar().showMessage(f"剪切数据已保存: {filepath}", 5000)
        except Exception as exc:
            self.window.statusBar().showMessage(f"保存剪切数据失败: {exc}", 5000)

    def has_active_workers(self) -> bool:
        return any(
            w is not None
            for w in (
                self.chassis_worker,
                self.pen_motor_worker,
                self.sensor_worker,
                self.imu_worker,
            )
        ) or self.vision_controller.is_busy()

    def request_shutdown(self) -> bool:
        """若仍有活跃设备线程，发起安全断开并延迟关闭窗口；否则允许立即关闭。"""
        if not self.has_active_workers():
            self.stop_experiment_recording()
            return True
        self._close_pending = True
        self.disconnect_all()
        self.disconnect_imu()
        self.vision_controller.request_shutdown()
        if not self.has_active_workers():
            self.stop_experiment_recording()
            return True
        return False

    def _finish_pending_close(self) -> None:
        if self._close_pending and not self.has_active_workers():
            self._close_pending = False
            self.stop_experiment_recording()
            self.window.close()


class FusionMainWindow(MainWindow):
    """接入安全停机生命周期的融合主窗口。"""

    def __init__(self, settings_path: str | None = None) -> None:
        super().__init__(settings_path=settings_path)
        self.controller = AppController(self)

    def closeEvent(self, event) -> None:
        if not self.controller.request_shutdown():
            event.ignore()
            return
        super().closeEvent(event)


def main() -> int:
    configure_windows_app_identity()
    app = QApplication(sys.argv)
    app.setStyle("Fusion")
    window = FusionMainWindow()
    window.show()
    return app.exec()


if __name__ == "__main__":
    raise SystemExit(main())

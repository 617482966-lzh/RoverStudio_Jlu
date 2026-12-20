# -*- coding: utf-8 -*-
"""符合人类驾驶直觉的交互式汽车方向盘控件。

提供四种驾驶模式：
- ``drive`` (D 前进)：以设定直线速度前进，左右打盘连续比例弧线转向；
- ``reverse`` (R 倒车)：按真实汽车倒车直觉，左打盘向左后方弧线倒车、右打盘向右后方弧线倒车；
- ``spin`` (⟳ 原地)：四驱差速原地零半径转向（中心死区静止）；
- ``joystick`` (✥ 推拉)：单手纵向推拉油门 + 横向打方向盘一体控制。

安全约束：
- 松开鼠标、禁用控件或窗口失焦时方向盘自动回正 0°；
- 显式忽略滚轮事件，防止滚动界面误触发车辆运动。
"""

from __future__ import annotations

import math

from PySide6.QtCore import QPointF, QRectF, Qt, Signal
from PySide6.QtGui import QColor, QFont, QPainter, QPen
from PySide6.QtWidgets import QHBoxLayout, QPushButton, QSizePolicy, QVBoxLayout, QWidget

GEAR_DRIVE = "drive"
GEAR_REVERSE = "reverse"
GEAR_SPIN = "spin"
GEAR_JOYSTICK = "joystick"

GEAR_LABELS = (
    (GEAR_DRIVE, "D前进"),
    (GEAR_REVERSE, "R倒车"),
    (GEAR_SPIN, "◎原地"),
    (GEAR_JOYSTICK, "⊕推拉"),
)

GEAR_TOOLTIPS = {
    GEAR_DRIVE: "D前进：以设定直线速度前进，左右拖动转向",
    GEAR_REVERSE: "R倒车：按汽车倒车直觉，左打盘向左侧倒车",
    GEAR_SPIN: "◎原地：四驱差速原地零半径转向",
    GEAR_JOYSTICK: "⊕推拉：纵向前推油门/后拉倒车 + 横向转向",
}

MAX_WHEEL_DEG = 120.0
STEER_DEADZONE = 0.08
THROTTLE_DEADZONE = 0.12


def _apply_deadzone(value: float, deadzone: float) -> float:
    value = max(-1.0, min(1.0, float(value)))
    if abs(value) <= deadzone:
        return 0.0
    return (value - math.copysign(deadzone, value)) / (1.0 - deadzone)


def compute_wheel_velocity(
    steer_norm: float,
    throttle_norm: float,
    gear: str,
    max_speed: float,
    max_turn: float,
    steer_deadzone: float = STEER_DEADZONE,
    throttle_deadzone: float = THROTTLE_DEADZONE,
) -> tuple[float, float]:
    """将方向盘归一化输入转换为底盘指令 ``(vx, wz)``，精度 0.001。

    依据 STM32 ``balance.c`` 四驱差速运动学（``L = Vx - Wz*K, R = Vx + Wz*K``）：
    - ``Wz > 0`` 时左轮慢、右轮快：前进左转，倒车右倒；
    - ``Wz < 0`` 时左轮快、右轮慢：前进右转，倒车左倒。
    """
    s = _apply_deadzone(steer_norm, steer_deadzone)
    t = _apply_deadzone(throttle_norm, throttle_deadzone)
    max_speed = max(0.0, min(0.1, float(max_speed)))
    max_turn = max(0.0, min(0.1, float(max_turn)))

    if gear == GEAR_DRIVE:
        vx = max_speed
        wz = -s * max_turn
    elif gear == GEAR_REVERSE:
        vx = -max_speed
        wz = +s * max_turn
    elif gear == GEAR_SPIN:
        vx = 0.0
        wz = -s * max_turn
    elif gear == GEAR_JOYSTICK:
        vx = t * max_speed
        if vx > 1e-6:
            wz = -s * max_turn
        elif vx < -1e-6:
            wz = +s * max_turn
        else:
            wz = -s * max_turn
    else:
        raise ValueError(f"未知方向盘档位: {gear}")

    vx_q = round(max(-0.1, min(0.1, vx)), 3)
    wz_q = round(max(-0.1, min(0.1, wz)), 3)
    if abs(vx_q) < 1e-6:
        vx_q = 0.0
    if abs(wz_q) < 1e-6:
        wz_q = 0.0
    return vx_q, wz_q


class _SteeringCanvas(QWidget):
    """抗锯齿三辐方向盘矢量画布。"""

    def __init__(self, owner: "SteeringWheelWidget") -> None:
        super().__init__(owner)
        self._owner = owner
        self.setMinimumSize(136, 108)
        self.setMaximumHeight(130)
        self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)
        self.setMouseTracking(False)
        self.setCursor(Qt.CursorShape.OpenHandCursor)

    def wheelEvent(self, event) -> None:
        # 显式忽略滚轮，防止浏览左栏时误触改变方向盘
        event.ignore()

    def mousePressEvent(self, event) -> None:
        if event.button() == Qt.MouseButton.LeftButton and self._owner.isEnabled():
            self.setCursor(Qt.CursorShape.ClosedHandCursor)
            self._owner._handle_press(event.position())
            event.accept()
            return
        super().mousePressEvent(event)

    def mouseMoveEvent(self, event) -> None:
        if self._owner._dragging and (event.buttons() & Qt.MouseButton.LeftButton):
            self._owner._handle_move(event.position())
            event.accept()
            return
        super().mouseMoveEvent(event)

    def mouseReleaseEvent(self, event) -> None:
        if event.button() == Qt.MouseButton.LeftButton and self._owner._dragging:
            self.setCursor(Qt.CursorShape.OpenHandCursor)
            self._owner._handle_release()
            event.accept()
            return
        super().mouseReleaseEvent(event)

    def paintEvent(self, _event) -> None:
        painter = QPainter(self)
        painter.setRenderHint(QPainter.RenderHint.Antialiasing)

        dark = self._owner._dark_theme
        enabled = self._owner.isEnabled()
        gear = self._owner.gear
        steer = self._owner.steer_norm
        throttle = self._owner.throttle_norm

        accent_map = {
            GEAR_DRIVE: "#14a3a8" if dark else "#087f8c",
            GEAR_REVERSE: "#e67e22" if dark else "#c87116",
            GEAR_SPIN: "#42a5f5" if dark else "#1d4ed8",
            GEAR_JOYSTICK: "#9b7fe6" if dark else "#7557a8",
        }
        accent = QColor(accent_map.get(gear, "#14a3a8") if enabled else "#64748b")
        bg = QColor("#12122a" if dark else "#ffffff")
        border = QColor("#3a3a52" if dark else "#aebdca")
        rim_color = QColor("#cbd5e1" if (dark and enabled) else ("#334155" if enabled else "#94a3b8"))
        spoke_color = QColor("#334155" if dark else "#cbd5e1")
        text_color = QColor("#e2e8f0" if dark else "#1e293b")
        muted_color = QColor("#94a3b8" if dark else "#64748b")

        w, h = self.width(), self.height()
        painter.setPen(QPen(border, 1.0))
        painter.setBrush(bg)
        painter.drawRoundedRect(QRectF(0.5, 0.5, w - 1, h - 1), 6, 6)

        cx, cy = w * 0.5, h * 0.54
        outer_r = min(w * 0.34, h * 0.42)
        wheel_r = outer_r * 0.80

        # 外圈 -120° ~ +120° 刻度轨道
        arc_rect = QRectF(cx - outer_r, cy - outer_r, outer_r * 2, outer_r * 2)
        painter.setPen(QPen(border, 3.0, Qt.PenStyle.SolidLine, Qt.PenCapStyle.RoundCap))
        painter.setBrush(Qt.BrushStyle.NoBrush)
        # Qt drawArc 0° 在 3 点钟，逆时针为正；12 点钟为 90°
        painter.drawArc(arc_rect, int((90 - MAX_WHEEL_DEG) * 16), int(MAX_WHEEL_DEG * 2 * 16))

        angle_deg = steer * MAX_WHEEL_DEG
        if abs(angle_deg) > 0.5:
            painter.setPen(QPen(accent, 4.0, Qt.PenStyle.SolidLine, Qt.PenCapStyle.RoundCap))
            painter.drawArc(arc_rect, 90 * 16, int(-angle_deg * 16))

        # 12 点钟零位标记
        painter.setPen(QPen(muted_color, 1.5))
        painter.drawLine(QPointF(cx, cy - outer_r - 4), QPointF(cx, cy - outer_r + 3))

        # 旋转方向盘（轮圈 + 三辐 + 12 点回正标）
        painter.save()
        painter.translate(cx, cy)
        painter.rotate(angle_deg)

        painter.setPen(QPen(rim_color, 7.5))
        painter.setBrush(Qt.BrushStyle.NoBrush)
        painter.drawEllipse(QPointF(0, 0), wheel_r, wheel_r)

        painter.setPen(QPen(spoke_color, 5.5, Qt.PenStyle.SolidLine, Qt.PenCapStyle.RoundCap))
        for deg in (165.0, 15.0, 90.0):
            rad = math.radians(deg)
            painter.drawLine(
                QPointF(math.cos(rad) * wheel_r * 0.32, math.sin(rad) * wheel_r * 0.32),
                QPointF(math.cos(rad) * wheel_r * 0.92, math.sin(rad) * wheel_r * 0.92),
            )

        # 顶部 12 点钟回正色带
        painter.setPen(QPen(accent, 7.5, Qt.PenStyle.SolidLine, Qt.PenCapStyle.FlatCap))
        top_rect = QRectF(-wheel_r, -wheel_r, wheel_r * 2, wheel_r * 2)
        painter.drawArc(top_rect, 82 * 16, 16 * 16)
        painter.restore()

        # 中心轮毂
        hub_r = wheel_r * 0.36
        painter.setPen(QPen(accent, 1.5))
        painter.setBrush(QColor("#1e293b" if dark else "#f1f5f9"))
        painter.drawEllipse(QPointF(cx, cy), hub_r, hub_r)

        painter.setPen(text_color if enabled else muted_color)
        painter.setFont(QFont("Microsoft YaHei UI", 8, QFont.Weight.Bold))
        hub_text = f"{angle_deg:+.0f}°" if abs(angle_deg) >= 1.0 else "0°"
        painter.drawText(
            QRectF(cx - hub_r, cy - hub_r, hub_r * 2, hub_r * 2),
            Qt.AlignmentFlag.AlignCenter,
            hub_text,
        )

        # 推拉模式附加纵向油门指示条（右侧）
        if gear == GEAR_JOYSTICK:
            bar_x = w - 16
            bar_h = h - 24
            bar_y = 12
            painter.setPen(QPen(border, 1))
            painter.setBrush(QColor("#1e1e36" if dark else "#e2e8f0"))
            painter.drawRoundedRect(QRectF(bar_x, bar_y, 7, bar_h), 3, 3)
            mid_y = bar_y + bar_h * 0.5
            fill_h = -(throttle * (bar_h * 0.48))
            painter.setPen(Qt.PenStyle.NoPen)
            painter.setBrush(accent)
            if fill_h < 0:
                painter.drawRoundedRect(QRectF(bar_x + 1, mid_y + fill_h, 5, -fill_h), 2, 2)
            elif fill_h > 0:
                painter.drawRoundedRect(QRectF(bar_x + 1, mid_y, 5, fill_h), 2, 2)

        # 左右两侧辅助说明（档位与直觉方向提示）
        painter.setFont(QFont("Microsoft YaHei UI", 8))
        painter.setPen(muted_color)
        gear_short = {
            GEAR_DRIVE: "D · 前进",
            GEAR_REVERSE: "R · 倒车",
            GEAR_SPIN: "⟳ · 原地",
            GEAR_JOYSTICK: "✥ · 推拉",
        }[gear]
        painter.drawText(QRectF(6, 4, 76, 18), Qt.AlignmentFlag.AlignLeft, gear_short)

        vx, wz = self._owner.current_velocity_preview()
        if not enabled:
            hint = "未连接底盘"
        elif self._owner._dragging:
            hint = f"Vx{vx:+.3f}\nWz{wz:+.3f}"
        else:
            hint = "按住拖动\n松手即停"
        painter.drawText(QRectF(6, h - 32, 84, 28), Qt.AlignmentFlag.AlignLeft, hint)

        dir_hint = ""
        if self._owner._dragging:
            if abs(_apply_deadzone(steer, STEER_DEADZONE)) == 0.0:
                dir_hint = "直行" if gear in (GEAR_DRIVE, GEAR_REVERSE) else "回中"
            elif gear == GEAR_REVERSE:
                dir_hint = "↶ 左后倒" if steer < 0 else "右后倒 ↷"
            else:
                dir_hint = "↶ 左转" if steer < 0 else "右转 ↷"
        painter.setPen(accent if dir_hint else muted_color)
        painter.drawText(QRectF(w - 86, 4, 66, 18), Qt.AlignmentFlag.AlignRight, dir_hint)
        painter.end()


class SteeringWheelWidget(QWidget):
    """带档位选择、连续比例转向与松手回正停车的汽车方向盘面板。"""

    steering_started = Signal(float, float)
    steering_changed = Signal(float, float)
    steering_released = Signal(str)

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self._dark_theme = True
        self._gear = GEAR_DRIVE
        self._steer_norm = 0.0
        self._throttle_norm = 0.0
        self._max_speed = 0.01
        self._max_turn = 0.05
        self._dragging = False

        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(4)

        gear_row = QHBoxLayout()
        gear_row.setContentsMargins(0, 0, 0, 0)
        gear_row.setSpacing(2)
        self._gear_buttons: dict[str, QPushButton] = {}
        for gear_id, label in GEAR_LABELS:
            btn = QPushButton(label)
            btn.setCheckable(True)
            btn.setChecked(gear_id == self._gear)
            btn.setMinimumWidth(36)
            btn.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)
            btn.setToolTip(GEAR_TOOLTIPS[gear_id])
            btn.setProperty("tabBtn", True)
            btn.setObjectName(f"gearBtn_{gear_id}")
            btn.clicked.connect(lambda _checked=False, gid=gear_id: self.set_gear(gid))
            gear_row.addWidget(btn)
            self._gear_buttons[gear_id] = btn
        layout.addLayout(gear_row)

        self.canvas = _SteeringCanvas(self)
        layout.addWidget(self.canvas)

    @property
    def gear(self) -> str:
        return self._gear

    @property
    def steer_norm(self) -> float:
        return self._steer_norm

    @property
    def throttle_norm(self) -> float:
        return self._throttle_norm

    @property
    def is_dragging(self) -> bool:
        return self._dragging

    def set_theme(self, dark: bool) -> None:
        self._dark_theme = bool(dark)
        self.canvas.update()

    def set_gear(self, gear: str) -> None:
        if gear not in self._gear_buttons:
            raise ValueError(f"不支持的方向盘档位: {gear}")
        self._gear = gear
        for gid, btn in self._gear_buttons.items():
            btn.setChecked(gid == gear)
        self.canvas.update()

    def set_limits(self, max_speed: float, max_turn: float) -> None:
        self._max_speed = max(0.0, min(0.1, float(max_speed)))
        self._max_turn = max(0.0, min(0.1, float(max_turn)))
        self.canvas.update()

    def current_velocity_preview(self) -> tuple[float, float]:
        return compute_wheel_velocity(
            self._steer_norm, self._throttle_norm, self._gear, self._max_speed, self._max_turn
        )

    def _compute_norms_from_pos(self, pos: QPointF) -> tuple[float, float]:
        w, h = max(1.0, float(self.canvas.width())), max(1.0, float(self.canvas.height()))
        cx, cy = w * 0.5, h * 0.54
        radius_x = max(36.0, min(w * 0.34, h * 0.42))
        radius_y = max(30.0, h * 0.36)
        steer = max(-1.0, min(1.0, (pos.x() - cx) / radius_x))
        throttle = max(-1.0, min(1.0, (cy - pos.y()) / radius_y))
        return steer, throttle

    def _handle_press(self, pos: QPointF) -> None:
        self._dragging = True
        self._steer_norm, self._throttle_norm = self._compute_norms_from_pos(pos)
        vx, wz = self.current_velocity_preview()
        self.canvas.update()
        self.steering_started.emit(vx, wz)

    def _handle_move(self, pos: QPointF) -> None:
        self._steer_norm, self._throttle_norm = self._compute_norms_from_pos(pos)
        vx, wz = self.current_velocity_preview()
        self.canvas.update()
        self.steering_changed.emit(vx, wz)

    def _handle_release(self) -> None:
        self.reset_center(emit_release=True, reason="方向盘已松开，已请求停止")

    def reset_center(self, emit_release: bool = False, reason: str = "方向盘回中，已请求停止") -> None:
        was_dragging = self._dragging
        self._dragging = False
        self._steer_norm = 0.0
        self._throttle_norm = 0.0
        self.canvas.setCursor(Qt.CursorShape.OpenHandCursor)
        self.canvas.update()
        if emit_release and was_dragging:
            self.steering_released.emit(reason)

    def show_command_pose(self, vx: float, wz: float) -> None:
        """被动显示微调按键触发的运动姿态，不触发新的控制信号。"""
        if self._dragging:
            return
        if abs(vx) < 1e-6 and abs(wz) < 1e-6:
            self._steer_norm = 0.0
            self._throttle_norm = 0.0
        else:
            max_w = max(0.001, self._max_turn)
            sign = 1.0 if vx < -1e-6 else -1.0
            self._steer_norm = max(-1.0, min(1.0, sign * (wz / max_w)))
            self._throttle_norm = max(-1.0, min(1.0, vx / max(0.001, self._max_speed)))
        self.canvas.update()

    def setEnabled(self, enabled: bool) -> None:
        if not enabled:
            self.reset_center(emit_release=False)
        super().setEnabled(enabled)
        self.canvas.setEnabled(enabled)
        for btn in self._gear_buttons.values():
            btn.setEnabled(enabled)
        self.canvas.update()

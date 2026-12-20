"""RoverStudio serial control with passive SDO motor monitoring.

Run with the common environment: python chassis_control_gui.py
The window never opens a serial port or sends motion automatically.
"""
import sys
import time

import serial
from serial.tools.list_ports import comports
from PySide6.QtCore import QEvent, QThread, QTimer, Qt, Signal
from PySide6.QtGui import QCloseEvent, QColor, QFont, QPalette
from PySide6.QtWidgets import (
    QApplication, QComboBox, QDoubleSpinBox, QGridLayout,
    QGroupBox, QHBoxLayout, QLabel, QMainWindow, QPushButton,
    QPlainTextEdit, QStyleFactory, QVBoxLayout, QWidget,
    QTableWidget, QTableWidgetItem, QAbstractItemView, QHeaderView,
)

from chassis_control import ControlSession, resolve_chassis_velocity
from fusion_control.port_selector import choose_chassis_port, rank_and_format_ports
from fusion_control.steering_wheel import SteeringWheelWidget


def light_palette():
    """Keep native text, popup lists and spin arrows readable on dark Windows."""
    palette = QPalette()
    colors = {
        QPalette.ColorRole.Window: '#eef2f6',
        QPalette.ColorRole.WindowText: '#17212f',
        QPalette.ColorRole.Base: '#ffffff',
        QPalette.ColorRole.AlternateBase: '#f1f5f9',
        QPalette.ColorRole.Text: '#17212f',
        QPalette.ColorRole.Button: '#e6edf5',
        QPalette.ColorRole.ButtonText: '#17212f',
        QPalette.ColorRole.Highlight: '#1d4ed8',
        QPalette.ColorRole.HighlightedText: '#ffffff',
        QPalette.ColorRole.ToolTipBase: '#ffffff',
        QPalette.ColorRole.ToolTipText: '#17212f',
        QPalette.ColorRole.PlaceholderText: '#475569',
        QPalette.ColorRole.Light: '#ffffff',
        QPalette.ColorRole.Midlight: '#e2e8f0',
        QPalette.ColorRole.Mid: '#94a3b8',
        QPalette.ColorRole.Dark: '#475569',
        QPalette.ColorRole.Shadow: '#334155',
        QPalette.ColorRole.Link: '#1d4ed8',
        QPalette.ColorRole.LinkVisited: '#5b21b6',
    }
    for role, color in colors.items():
        palette.setColor(role, QColor(color))
    for role in (QPalette.ColorRole.WindowText, QPalette.ColorRole.Text,
                 QPalette.ColorRole.ButtonText):
        palette.setColor(QPalette.ColorGroup.Disabled, role, QColor('#4b5563'))
    return palette


class SerialWorker(QThread):
    opened = Signal()
    update = Signal(dict)
    error = Signal(str)

    def __init__(self, port, parent=None):
        super().__init__(parent)
        self.port = port
        self.session = ControlSession()

    def run(self):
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
                self.session.tick(link)
                waiting = link.in_waiting
                if waiting:
                    data = link.read(min(waiting, 4096))
                    if data:
                        self.session.receive(data)
                # Monitoring may contain 47 objects per motor. Only create a
                # deep display snapshot at 10 Hz, not on every 5 ms I/O tick.
                with self.session.lock:
                    finished = self.session.closing and not self.session.pending_stop
                if finished:
                    break
                now = time.monotonic()
                if now >= next_update:
                    self.update.emit(self.session.snapshot())
                    next_update = now + 0.1
                self.msleep(5)
        except Exception as exc:
            failure = f'串口错误：{exc}。运动已取消。'
            if link is not None and link.is_open:
                errors = self.session.best_effort_stop(link)
                if errors:
                    failure += ' 零速帧未能全部写入，请用现场断电停车。'
            else:
                failure += ' 请关闭占用串口的软件，并从本机双击启动文件运行。'
        finally:
            self.session.enabled = False
            if link is not None:
                try:
                    link.close()
                except Exception as exc:
                    failure = (failure or '') + f' 关闭串口失败：{exc}'
            self.update.emit(self.session.snapshot())
            if failure:
                self.error.emit(failure)


class ControlWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.worker = None
        self.active_button = None
        self.close_pending = False
        self.worker_error = ''
        self._steering_hold_expired = False
        self.setWindowTitle('RoverStudio · 车辆简单控制')
        self.resize(1040, 850)
        self.setMinimumWidth(960)
        self.setPalette(light_palette())
        self.setStyleSheet('''
            QWidget { color: #17212f; }
            QMainWindow, QWidget#body { background: #eef2f6; }
            QLabel { color: #17212f; background: transparent; }
            QGroupBox { color: #17212f; background: #ffffff; border: 1px solid #aab8c7;
                border-radius: 8px; margin-top: 13px; padding: 14px 10px 8px; }
            QGroupBox::title { color: #17212f; subcontrol-origin: margin;
                left: 14px; padding: 0 5px; }
            QPushButton { min-height: 30px; padding: 3px 14px;
                color: #17212f; border: 1px solid #94a3b8;
                border-radius: 6px; background: #e6edf5; font-weight: 600; }
            QPushButton:hover:enabled { background: #d4e1ef; border-color: #475569; }
            QPushButton:pressed:enabled { background: #bccfe3; }
            QPushButton[role="primary"], QPushButton[role="direction"] {
                color: #ffffff; background: #1d4ed8; border-color: #1e40af; }
            QPushButton[role="primary"]:hover:enabled,
            QPushButton[role="direction"]:hover:enabled { background: #1e40af; }
            QPushButton[role="primary"]:pressed:enabled,
            QPushButton[role="direction"]:pressed:enabled { background: #1e3a8a; }
            QPushButton#stop { background: #b4232b; color: #ffffff;
                border-color: #8f1c23; font-weight: bold; }
            QPushButton#stop:hover:enabled { background: #941c24; }
            QPushButton#stop:pressed:enabled { background: #75151c; }
            QPushButton:disabled, QPushButton[role="primary"]:disabled,
            QPushButton[role="direction"]:disabled, QPushButton#stop:disabled {
                color: #4b5563; background: #e2e8f0; border: 1px dashed #94a3b8; }
            QPushButton:focus { outline: 2px solid #1d4ed8; outline-offset: 2px; }
            QComboBox { min-height: 28px; color: #17212f;
                background: #ffffff; border: 1px solid #94a3b8;
                border-radius: 5px; padding: 2px 5px;
                selection-background-color: #1d4ed8; selection-color: #ffffff; }
            QComboBox:focus { border: 2px solid #1d4ed8; }
            QComboBox:disabled {
                color: #4b5563; background: #e2e8f0; }
            QComboBox QAbstractItemView { color: #17212f; background: #ffffff;
                selection-background-color: #1d4ed8; selection-color: #ffffff;
                border: 1px solid #94a3b8; outline: 0; }
            QPlainTextEdit { color: #17212f; background: #ffffff;
                border: 1px solid #aab8c7; border-radius: 5px;
                selection-background-color: #1d4ed8; selection-color: #ffffff; }
            QToolTip { color: #17212f; background: #ffffff; border: 1px solid #94a3b8; }
        ''')
        body = QWidget(objectName='body')
        self.setCentralWidget(body)
        layout = QVBoxLayout(body)
        title = QLabel('移动探测车 · 串口试控')
        title.setStyleSheet('font-size: 22px; font-weight: 600; padding: 3px;')
        layout.addWidget(title)

        connection = QGroupBox('1  连接底盘 · 115200 / 8N1')
        row = QHBoxLayout(connection)
        self.port = QComboBox()
        self.port.setMinimumWidth(300)
        self.refresh = QPushButton('刷新')
        self.connect_button = QPushButton('连接')
        self.connect_button.setProperty('role', 'primary')
        row.addWidget(self.port, 1)
        row.addWidget(self.refresh)
        row.addWidget(self.connect_button)
        layout.addWidget(connection)
        self.connection_status = QLabel('未连接 · 串口打开后即可按住方向按钮试控')
        self.connection_status.setWordWrap(True)
        layout.addWidget(self.connection_status)

        control = QGroupBox('2  左侧拖拽方向盘 / 右侧按住十字方向键运动 · 松开即发送停止')
        grid = QGridLayout(control)
        self.speed = self.spin(0.001, 0.1, 0.01, 0.001, ' m/s', 3)
        self.turn = self.spin(0.001, 0.1, 0.05, 0.001, ' rad/s', 3)
        self.duration = self.spin(0.2, 10, 3, 0.2, ' s', 1)
        for col, (name, widget) in enumerate((('直线速度', self.speed),
                                             ('旋转速度', self.turn),
                                             ('单次最长', self.duration))):
            box = QHBoxLayout()
            box.addWidget(QLabel(name))
            box.addWidget(widget)
            grid.addLayout(box, 0, col)

        split_row = QHBoxLayout()
        split_row.setSpacing(12)

        self.steering_wheel = SteeringWheelWidget(self)
        self.steering_wheel.set_theme(False)
        self.steering_wheel.setMinimumWidth(230)
        self.steering_wheel.set_limits(self.speed.value(), self.turn.value())
        self.speed.valueChanged.connect(self._sync_steering_limits)
        self.turn.valueChanged.connect(self._sync_steering_limits)
        self.steering_wheel.steering_started.connect(self._on_steering_started)
        self.steering_wheel.steering_changed.connect(self._on_steering_changed)
        self.steering_wheel.steering_released.connect(self.stop_motion)
        split_row.addWidget(self.steering_wheel, 3)

        cross_grid = QGridLayout()
        cross_grid.setSpacing(6)
        self.buttons = []
        for label, x, z, r, c in (('↑  前进', 1, 0, 0, 1),
                                  ('↶  左旋', 0, 1, 1, 0),
                                  ('↷  右旋', 0, -1, 1, 2),
                                  ('↓  后退', -1, 0, 2, 1)):
            button = QPushButton(label)
            button.setProperty('role', 'direction')
            button.setMinimumHeight(42)
            button.pressed.connect(lambda b=button, vx=x, wz=z: self.start_motion(b, vx, wz))
            button.released.connect(self.release_motion)
            cross_grid.addWidget(button, r, c)
            self.buttons.append(button)
        self.stop_button = QPushButton('停止', objectName='stop')
        self.stop_button.setToolTip('立即停止（快捷键：空格 / Esc）')
        self.stop_button.setMinimumHeight(42)
        self.stop_button.clicked.connect(lambda: self.stop_motion('已请求停止；请观察实车确认'))
        cross_grid.addWidget(self.stop_button, 1, 1)
        for col in range(3):
            cross_grid.setColumnStretch(col, 1)
        split_row.addLayout(cross_grid, 2)
        grid.addLayout(split_row, 1, 0, 1, 3)

        self.motion_status = QLabel('请先连接底盘串口')
        self.motion_status.setWordWrap(True)
        grid.addWidget(self.motion_status, 2, 0, 1, 3)
        layout.addWidget(control)

        transmission = QGroupBox('3  指令发送与被动接收')
        transmission_layout = QVBoxLayout(transmission)
        self.counters = QLabel('TX 0 帧 / 0 B')
        self.feedback_status = QLabel('实测车速：--')
        self.feedback_status.setWordWrap(True)
        self.tx_hex = QLabel('TX  —')
        self.tx_hex.setWordWrap(True)
        self.tx_hex.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        self.tx_hex.setStyleSheet('font-family: Consolas; font-size: 12px;')
        transmission_layout.addWidget(self.counters)
        transmission_layout.addWidget(self.feedback_status)
        transmission_layout.addWidget(self.tx_hex)
        layout.addWidget(transmission)

        monitoring = QGroupBox('4  电机只读监测 · SDO 回传目标 10 Hz')
        monitoring_layout = QVBoxLayout(monitoring)
        self.monitor_status = QLabel('等待串口回传；SDO 查询由主控完成，上位机自动接收')
        self.monitor_status.setWordWrap(True)
        monitoring_layout.addWidget(self.monitor_status)
        self.motor_table = QTableWidget(4, 9)
        self.motor_table.setHorizontalHeaderLabels([
            '轮 / 节点', '位置(count)', '转速(rpm)', '电流(A)', '电压(V)',
            '温度(°C)', '状态字', '报警码', '数据状态'])
        self.motor_table.verticalHeader().setVisible(False)
        self.motor_table.setEditTriggers(QAbstractItemView.EditTrigger.NoEditTriggers)
        self.motor_table.setSelectionMode(QAbstractItemView.SelectionMode.NoSelection)
        self.motor_table.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.Stretch)
        self.motor_table.horizontalHeader().setSectionResizeMode(8, QHeaderView.ResizeMode.Fixed)
        self.motor_table.setColumnWidth(8, 200)
        self.motor_table.setMinimumHeight(158)
        self.motor_table.setMaximumHeight(184)
        monitoring_layout.addWidget(self.motor_table)
        self._update_motor_monitoring({})
        layout.addWidget(monitoring)
        self.log = QPlainTextEdit()
        self.log.setReadOnly(True)
        self.log.setMaximumBlockCount(150)
        self.log.setMaximumHeight(100)
        layout.addWidget(self.log)
        note = QLabel('上电后等待约 10 秒，手柄回中。串口发送成功不代表车辆已执行。\n'
                      '串口“停止”属于软件停车；首次试动请架空车轮，保留现场断电方式。')
        note.setWordWrap(True)
        note.setStyleSheet('color: #475569; font-size: 12px;')
        layout.addWidget(note)

        self.refresh.clicked.connect(self.refresh_ports)
        self.connect_button.clicked.connect(self.toggle_connection)
        self.timer = QTimer(self)
        self.timer.setInterval(50)
        self.timer.timeout.connect(self.refresh_hold)
        self.timer.start()
        QApplication.instance().installEventFilter(self)
        self.refresh_ports()
        self.set_controls(False)
        self.append_log('就绪。默认直线速度 0.01 m/s，单次最多 3 秒。')

    @staticmethod
    def spin(low, high, value, step, suffix, decimals):
        spin = QDoubleSpinBox()
        spin.setPalette(light_palette())
        spin.setMinimumHeight(34)
        spin.setDecimals(decimals)
        spin.setRange(low, high)
        spin.setSingleStep(step)
        spin.setValue(value)
        spin.setSuffix(suffix)
        spin.setKeyboardTracking(False)
        return spin

    def append_log(self, text):
        self.log.appendPlainText(f'{time.strftime("%H:%M:%S")}  {text}')

    def refresh_ports(self):
        previous = self.port.currentData()
        self.port.clear()
        try:
            raw_ports = list(comports())
            ranked = rank_and_format_ports(raw_ports)
            for dev, label, _rec in ranked:
                self.port.addItem(label, dev)
            preferred = choose_chassis_port(raw_ports)
            target = preferred if (preferred and self.port.findData(preferred) >= 0) else previous
            index = self.port.findData(target) if target else -1
            if index < 0 and ranked:
                index = 0
            if index >= 0:
                self.port.setCurrentIndex(index)
            if not raw_ports:
                self.port.addItem('未发现串口，请连接 USB 转串口后刷新', None)
        except Exception as exc:
            self.append_log(f'串口枚举失败：{exc}')

    def set_controls(self, connected):
        self.stop_button.setEnabled(connected)
        for button in self.buttons:
            button.setEnabled(connected)
        self.steering_wheel.setEnabled(connected)
        self.port.setEnabled(self.worker is None)
        self.refresh.setEnabled(self.worker is None)

    def toggle_connection(self):
        if self.worker is not None:
            self.disconnect_port()
            return
        port = self.port.currentData()
        if not port:
            self.append_log('请先选择实际连接底盘的串口。')
            return
        # A repeated COM name could address a different physical adapter.
        try:
            if sum(p.device.upper() == port.upper() for p in comports()) != 1:
                raise ValueError('串口消失或名称重复，请在设备管理器处理后刷新。')
        except Exception as exc:
            self.append_log(str(exc))
            return
        self.worker_error = ''
        self.counters.setText('TX 0 帧 / 0 B')
        self.feedback_status.setText('实测车速：--')
        self.feedback_status.setToolTip('')
        self.tx_hex.setText('TX  —')
        self.worker = SerialWorker(port, self)
        self.worker.opened.connect(self.on_opened)
        self.worker.update.connect(self.on_update)
        self.worker.error.connect(self.on_error)
        self.worker.finished.connect(self.on_finished)
        self.connection_status.setText(f'正在连接 {port}…')
        self.connect_button.setEnabled(False)
        self.set_controls(False)
        self.worker.start()

    def on_opened(self):
        if self.worker.session.closing:
            return
        self.worker.session.set_enabled(True)
        self.connection_status.setText(f'串口已打开：{self.worker.port} · 可直接按住方向按钮试控')
        self.connect_button.setText('断开')
        self.connect_button.setEnabled(True)
        self.set_controls(True)
        self.append_log('串口已打开，可直接试控；同一连接被动接收 SDO 监测。')

    def _sync_steering_limits(self):
        self.steering_wheel.set_limits(self.speed.value(), self.turn.value())

    def _on_steering_started(self, vx, wz):
        if self.worker is None:
            return
        self._steering_hold_expired = False
        if (vx, wz) == (0.0, 0.0):
            return
        if self.worker.session.start(vx, wz, self.duration.value()):
            self.append_log(f'方向盘启动 · Vx={vx:+.3f}, Wz={wz:+.3f}, 最长 {self.duration.value():g} 秒')

    def _on_steering_changed(self, vx, wz):
        if self.worker is None or self._steering_hold_expired:
            return
        ok = self.worker.session.update_target(vx, wz, duration=self.duration.value())
        if not ok and (vx, wz) != (0.0, 0.0):
            self._steering_hold_expired = True
            self.steering_wheel.reset_center(emit_release=False)
            self.append_log('方向盘单次时间已到，已自动回中停止')

    def start_motion(self, button, x, z):
        if self.worker is None:
            return
        if self.worker.session.start(round(x * self.speed.value(), 3),
                                     round(z * self.turn.value(), 3), self.duration.value()):
            self.active_button = button
            self.append_log(f'{button.text()} · 单次最长 {self.duration.value():g} 秒')

    def release_motion(self):
        if self.active_button is not None:
            self.stop_motion('按钮已松开，已请求停止')

    def stop_motion(self, reason):
        self.active_button = None
        self._steering_hold_expired = False
        self.steering_wheel.reset_center(emit_release=False)
        if self.worker:
            self.worker.session.stop(reason)
            self.append_log(reason)

    def refresh_hold(self):
        if self.active_button is not None and self.worker is not None:
            if (self.isActiveWindow() and self.active_button.isDown()
                    and QApplication.mouseButtons() & Qt.MouseButton.LeftButton):
                self.worker.session.heartbeat()
            else:
                self.stop_motion('按压已结束或窗口失焦，已请求停止')
        if self.steering_wheel.is_dragging and self.worker is not None:
            if self.isActiveWindow() and QApplication.mouseButtons() & Qt.MouseButton.LeftButton:
                self.worker.session.heartbeat()
            else:
                self.steering_wheel.reset_center(emit_release=True, reason='方向盘失焦或按压结束，已请求停止')

    def eventFilter(self, watched, event):
        kind = event.type()
        if kind in (QEvent.Type.ApplicationDeactivate, QEvent.Type.WindowDeactivate):
            if self.active_button is not None:
                self.stop_motion('窗口失焦，已请求停止')
            if self.steering_wheel.is_dragging:
                self.steering_wheel.reset_center(emit_release=True, reason='窗口失焦，方向盘已回中停止')
        elif kind == QEvent.Type.MouseButtonRelease:
            if self.active_button is not None:
                self.stop_motion('按钮已松开，已请求停止')
            if self.steering_wheel.is_dragging:
                self.steering_wheel.reset_center(emit_release=True, reason='方向盘已松开，已请求停止')
        elif kind == QEvent.Type.KeyPress and event.key() in (Qt.Key.Key_Space, Qt.Key.Key_Escape):
            if self.worker is not None:
                self.stop_motion('快捷键停止；请观察实车确认')
                return True
        return super().eventFilter(watched, event)

    def on_update(self, state):
        vx, wz = state['target']
        self.steering_wheel.show_command_pose(vx, wz)
        text = state['reason']
        if state['moving']:
            text += f'  Vx={vx:+.3f} m/s  Wz={wz:+.3f} rad/s  剩余 {state["remaining"]:.1f} s'
        self.motion_status.setText(text)
        self.counters.setText(f'TX {state["tx_frames"]} 帧 / {state["tx_bytes"]} B'
                              f'   RX {state["rx_bytes"]} B / 底盘 {state["valid_frames"]} 帧'
                              f' / SDO {state.get("sdo_frames", 0)} 帧')
        vel_info = state.get('chassis_velocity')
        if vel_info is None and (state.get('telemetry') is not None or state.get('motor_monitoring')):
            vel_info = resolve_chassis_velocity(state.get('telemetry'), state.get('motor_monitoring'))
        if vel_info is not None:
            fb_vx = float(vel_info['vx_m_s'])
            fb_wz = float(vel_info['wz_rad_s'])
            src_kind = str(vel_info.get('source') or '')
            stale_w = [str(w) for w in (vel_info.get('stale_wheels') or ()) if str(w)]
            miss_txt = ''.join(stale_w)
            if src_kind in ('sdo_velocity', 'sdo_velocity_partial'):
                tag = (
                    'SDO 0.1rpm · D=0.15m'
                    if src_kind == 'sdo_velocity'
                    else f'SDO 余轮降级(缺{miss_txt}轮) · D=0.15m'
                )
                self.feedback_status.setText(
                    f'实测车速：Vx={fb_vx:+.4f} m/s ({fb_vx * 1000.0:+.2f} mm/s)  '
                    f'Wz={fb_wz:+.4f} rad/s  [{tag}]'
                )
                telem = state.get('telemetry')
                if telem is not None:
                    self.feedback_status.setToolTip(
                        f'24B 标准帧原始回传: Vx={telem["vx_m_s"]:+.3f} m/s, Wz={telem["wz_rad_s"]:+.3f} rad/s'
                    )
                else:
                    self.feedback_status.setToolTip('')
            else:
                self.feedback_status.setText(
                    f'实测车速：Vx={fb_vx:+.3f} m/s ({fb_vx * 1000.0:+.1f} mm/s)  '
                    f'Wz={fb_wz:+.3f} rad/s  [24B 1mm/s]'
                )
                self.feedback_status.setToolTip(
                    f'SDO 缺{miss_txt}轮，已回退 24B 标准帧' if stale_w else ''
                )
        else:
            self.feedback_status.setText('实测车速：--')
            self.feedback_status.setToolTip('')
        self.tx_hex.setText('TX  ' + (state['last_tx'] or '—'))
        self._update_motor_monitoring(state.get('motor_monitoring', {}))
        sdo_age = state.get('sdo_age')
        if sdo_age is None:
            if state.get('rx_bytes', 0) == 0:
                message = '等待串口回传'
            elif state.get('valid_frames', 0) > 0:
                message = ('已收到底盘反馈，但尚无电机监测；'
                           '请确认下载含 SDO / 压缩回传的新固件')
            else:
                message = '已收到串口字节，但未解码到电机监测；请核对连接和回传协议'
            self.monitor_status.setText(message + '。SDO 查询由主控完成，上位机自动接收')
        elif sdo_age > 0.5:
            self.monitor_status.setText(f'SDO 回传已过期：最后收到于 {sdo_age:.1f} 秒前')
        else:
            self.monitor_status.setText(f'SDO 回传 {state.get("sdo_frames", 0)} 帧'
                                        f' · 最近 {sdo_age:.2f} 秒前；有效性按每项标志显示')

    def _update_motor_monitoring(self, monitoring):
        names = ('POSITION', 'VELOCITY', 'CURRENT', 'VOLTAGE',
                 'TEMPERATURE', 'STATUS', 'ALARM')
        for row_index, name in enumerate('ABCD'):
            row = monitoring.get(name, {})
            node = row.get('node_id')
            first = QTableWidgetItem(f'{name} / {node if node is not None else "--"}')
            self.motor_table.setItem(row_index, 0, first)
            fresh_count = 0
            valid_count = 0
            unsupported_count = 0
            for column, field_name in enumerate(names, 1):
                field = row.get('fields', {}).get(field_name)
                text = '--'
                tooltip = '尚未收到该项 SDO 测量'
                if field is not None:
                    if field.get('unsupported'):
                        unsupported_count += 1
                        text = '不支持'
                        tooltip = '电机返回不支持该对象；没有使用虚构值'
                    elif field.get('valid'):
                        valid_count += 1
                        tooltip = f'原始值: {field.get("raw")}; 最近有效值: {field.get("value")}'
                        if not field.get('fresh'):
                            text = '过期'
                        else:
                            fresh_count += 1
                            value = field['value']
                            if field_name in ('STATUS', 'ALARM'):
                                text = f'0x{int(value):04X}'
                            elif field_name in ('POSITION', 'TEMPERATURE'):
                                text = f'{value:g}'
                            elif field_name == 'VELOCITY':
                                text = f'{value:.1f}'
                            else:
                                text = f'{value:.3f}'
                item = QTableWidgetItem(text)
                item.setToolTip(tooltip)
                self.motor_table.setItem(row_index, column, item)
            status = f'{fresh_count}/{len(names)} 项新鲜'
            if unsupported_count == len(names):
                status = '对象不支持'
            elif not valid_count and node is not None:
                status = '已收监测/电机数据未就绪'
            elif not valid_count:
                status = '等待监测'
            elif not fresh_count:
                status = '过期'
            self.motor_table.setItem(row_index, 8, QTableWidgetItem(status))

    def disconnect_port(self):
        if self.worker is None or self.worker.session.closing:
            return
        self.active_button = None
        self.worker.session.shutdown()
        self.set_controls(False)
        self.connect_button.setEnabled(False)
        self.connection_status.setText('正在发送零速帧，随后断开…')

    def on_error(self, message):
        self.worker_error = message
        self.connection_status.setText(message)
        self.append_log(message)

    def on_finished(self):
        old_worker = self.worker
        self.worker = None
        self.active_button = None
        self.set_controls(False)
        self.feedback_status.setText('实测车速：--')
        self.feedback_status.setToolTip('')
        self.connect_button.setEnabled(True)
        self.connect_button.setText('连接')
        if not self.worker_error:
            self.connection_status.setText('已断开 · 请观察实车是否停止')
        self.append_log('串口工作线程已结束；不会自动重连或恢复运动。')
        old_worker.deleteLater()
        if self.close_pending:
            self.close()

    def closeEvent(self, event: QCloseEvent):
        if self.worker is not None:
            self.close_pending = True
            self.disconnect_port()
            event.ignore()
        else:
            QApplication.instance().removeEventFilter(self)
            event.accept()


def main():
    app = QApplication(sys.argv)
    app.setStyle(QStyleFactory.create('Fusion'))
    app.setPalette(light_palette())
    app.setFont(QFont('Microsoft YaHei UI', 10))
    window = ControlWindow()
    window.show()
    return app.exec()


if __name__ == '__main__':
    raise SystemExit(main())

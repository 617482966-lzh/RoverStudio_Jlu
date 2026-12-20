# -*- coding: utf-8 -*-
"""探测车与贯入仪融合总控主窗口。

将底盘串口控制/10 Hz SDO 监测表与贯入剪切试验 V2 紧凑工作区融合于同一窗口，
采用深空暗色与明亮双主题、防卡顿批渲染以及模块扩展页注册接口。
"""

from __future__ import annotations

import json
import os
import sys
import time
from collections import deque
from datetime import datetime

import matplotlib

matplotlib.use("QtAgg")
from matplotlib.backends.backend_qtagg import FigureCanvasQTAgg as FigureCanvas
from matplotlib.figure import Figure
from matplotlib.ticker import MaxNLocator

from PySide6.QtCore import QByteArray, QEvent, QSettings, QStandardPaths, Qt, QTimer, Signal, Slot
from PySide6.QtGui import QColor, QIcon, QKeySequence, QPixmap, QShortcut
from PySide6.QtUiTools import QUiLoader
from PySide6.QtWidgets import (
    QAbstractItemView,
    QApplication,
    QComboBox,
    QFileDialog,
    QGridLayout,
    QHBoxLayout,
    QHeaderView,
    QMainWindow,
    QPushButton,
    QSizePolicy,
    QSplitter,
    QTableWidgetItem,
    QWidget,
)

try:
    from can_sdo_feedback import resolve_chassis_velocity
except ImportError:
    _proj_root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    if _proj_root not in sys.path:
        sys.path.insert(0, _proj_root)
    from can_sdo_feedback import resolve_chassis_velocity

from plot_renderer import TimeSeriesPlotRenderer, XYCurvePlotRenderer
from steering_wheel import SteeringWheelWidget
from vision_panel import VisionMeasurementPanel

try:
    from penetration_motor_control import PenetrationMotorController
except ImportError:
    from pen.penetration_motor_control import PenetrationMotorController

matplotlib.rcParams["font.sans-serif"] = [
    "Microsoft YaHei",
    "SimHei",
    "DejaVu Sans",
]
matplotlib.rcParams["axes.unicode_minus"] = False

RESOURCE_DIR = os.path.abspath(
    getattr(sys, "_MEIPASS", os.path.dirname(os.path.abspath(__file__)))
)
APPLICATION_DIR = os.path.abspath(
    os.path.dirname(sys.executable)
    if getattr(sys, "frozen", False)
    else os.path.dirname(os.path.abspath(__file__))
)
SETTINGS_PATH = os.path.join(APPLICATION_DIR, "rover_fusion_control.ini")
UI_PATH = os.path.join(RESOURCE_DIR, "main_window.ui")
LOGO_PATH = os.path.join(RESOURCE_DIR, "picture", "jlu.png")
WINDOWS_ICON_PATH = os.path.join(RESOURCE_DIR, "picture", "jlu.ico")
ICON_PATH = WINDOWS_ICON_PATH if os.path.isfile(WINDOWS_ICON_PATH) else LOGO_PATH

SENSOR_HISTORY_SAMPLES = 15000
RENDER_INTERVAL_MS = 100
SENSOR_MODE_RS485 = "rs485"
SENSOR_MODE_DAQ = "daq"
CHASSIS_DRIVE_MODE_CLICK = "click"
CHASSIS_DRIVE_MODE_HOLD = "hold"
DEFAULT_STEERING_MAX_WZ_RAD_S = 0.05
DEFAULT_STEERING_DURATION_S = 10.0
LAYOUT_SETTINGS_VERSION = 1
DEFAULT_WINDOW_SIZE = (1680, 960)
DEFAULT_SPLITTER_SIZES = {
    "mainSplitter": [428, 1476],
    "leftColumnSplitter": [755, 260],
    "rightMainSplitter": [825, 190],
    "upperWorkSplitter": [845, 635],
    "curvePairSplitter": [400, 400, 0],
    "visionBodySplitter": [520, 178],
}


def _parse_bool(val, default: bool) -> bool:
    if val is None:
        return default
    if isinstance(val, bool):
        return val
    return str(val).strip().lower() in ("1", "true", "yes", "on")
PARAM_WIDGETS = (
    "chassisSpeedSpin",
    "chassisDistSpin",
    "penSpeedSpin",
    "penDistSpin",
    "penForceLimitSpin",
    "cutSpeedSpin",
    "cutAngleSpin",
    "cutTorqueLimitSpin",
)
PATH_WIDGETS = ("penSavePath", "penFileName", "cutSavePath", "cutFileName")
PEN_DRIVE_PROFILE_VERSION = 2
_LEGACY_PEN_DRIVE_V1 = {
    "current_ma": 1200,
    "subdivision": 10000,
    "start_speed": 30,
    "acc_time": 200,
    "dec_time": 200,
    "reverse_settle_ms": 250,
}
PEN_DRIVE_DEFAULTS = {
    "current_ma": PenetrationMotorController.DEFAULT_CURRENT_MA,
    "subdivision": PenetrationMotorController.DEFAULT_SUBDIVISION,
    "start_speed": PenetrationMotorController.DEFAULT_START_SPEED,
    "acc_time": PenetrationMotorController.DEFAULT_ACC_TIME,
    "dec_time": PenetrationMotorController.DEFAULT_DEC_TIME,
    "reverse_settle_ms": int(round(PenetrationMotorController.DEFAULT_REVERSE_SETTLE_S * 1000)),
}
PEN_DRIVE_INI_MAP = (
    ("penCurrentSpin", "pen_drive/current_ma", "current_ma"),
    ("penSubdivCombo", "pen_drive/subdivision", "subdivision"),
    ("penStartSpeedSpin", "pen_drive/start_speed", "start_speed"),
    ("penAccTimeSpin", "pen_drive/acc_time", "acc_time"),
    ("penDecTimeSpin", "pen_drive/dec_time", "dec_time"),
    ("penSettleMsSpin", "pen_drive/reverse_settle_ms", "reverse_settle_ms"),
)

LIGHT_ON = (
    "background-color:#00c853;border-radius:5px;"
    "min-width:10px;max-width:10px;min-height:10px;max-height:10px;"
)
LIGHT_OFF = (
    "background-color:#ff5252;border-radius:5px;"
    "min-width:10px;max-width:10px;min-height:10px;max-height:10px;"
)

DARK_STYLE = """
QMainWindow { background-color: #1c1c2e; }
QWidget { background-color: #1c1c2e; color: #c8ccd4; font-family: "Microsoft YaHei UI", "Segoe UI Symbol", sans-serif; font-size: 12px; }
QGroupBox {
    color: #d0d4dc; border: 1px solid #3a3a52; border-radius: 5px;
    margin-top: 11px; padding-top: 9px; font-weight: bold; font-size: 12px;
}
QGroupBox::title { subcontrol-origin: margin; left: 10px; padding: 0 6px; color: #14a3a8; }
QGroupBox#chassisGroup { border-color: #35588a; }
QGroupBox#penGroup { border-color: #2b6770; }
QGroupBox#cutGroup { border-color: #70512b; }
QGroupBox#visionGroup, QGroupBox#rockResultGroup { border-color: #26785e; }
QFrame#topHeaderFrame {
    background-color: #22233a;
    border: 1px solid #3a3a52;
    border-radius: 5px;
}
QFrame#tileVx, QFrame#tileWz, QFrame#tileVolt, QFrame#tilePen, QFrame#tileCut, QFrame#tileForce, QFrame#tileTorque,
QFrame#tileImuAccel, QFrame#tileImuGyro, QFrame#tileImuAttitude {
    background-color: #16172d;
    border: 1px solid #303352;
    border-radius: 4px;
}
QLabel { color: #c8ccd4; background: transparent; }
QPushButton {
    background-color: #2d2d46; color: #c8ccd4; border: 1px solid #3a3a52;
    border-radius: 4px; padding: 3px 4px; min-height: 23px; font-size: 12px;
}
QPushButton:hover { background-color: #3a3a5a; border-color: #14a3a8; }
QPushButton:pressed { background-color: #14a3a8; color: #ffffff; }
QPushButton:disabled { background-color: #1e1e32; color: #5a5a6e; border-color: #2a2a40; }

QPushButton#chassisConnectBtn, QPushButton#penMotorConnectBtn, QPushButton#sensorConnectBtn,
QPushButton#imuConnectBtn, QPushButton#visionStartBtn, QPushButton#visionQuickStartBtn {
    background-color: #1a6b3c; border-color: #28a745; color: #ffffff; font-weight: bold;
}
QPushButton#chassisConnectBtn[connected="true"],
QPushButton#penMotorConnectBtn[connected="true"],
QPushButton#sensorConnectBtn[connected="true"],
QPushButton#imuConnectBtn[connected="true"],
QPushButton#visionStartBtn[running="true"],
QPushButton#visionQuickStartBtn[running="true"] {
    background-color: #6b2a2a; border-color: #dc3545; color: #ffffff;
}
QPushButton#visionSaveBtn {
    background-color: #197348; border-color: #2eb872; color: #ffffff; font-weight: bold;
}
QPushButton#connectAllBtn { background-color: #145c63; border-color: #16a6ad; color: #f4ffff; font-weight: bold; }
QPushButton#connectAllBtn[connected="true"] { background-color: #6b2a2a; border-color: #dc3545; color: #ffffff; }

QPushButton#chassisFwdDistBtn, QPushButton#chassisBwdDistBtn {
    background-color: #165b66; border-color: #14a3a8; color: #f4ffff; font-weight: bold;
    min-width: 58px; min-height: 28px; padding: 2px 4px;
}
QPushButton#chassisFwdDistBtn:hover, QPushButton#chassisBwdDistBtn:hover {
    background-color: #1b7280;
}
QPushButton#chassisZeroOdomBtn {
    background-color: #6b5a1a; border-color: #d1aa00; color: #fff5bd; font-weight: bold;
    min-width: 58px; min-height: 28px; padding: 2px 4px;
}
QPushButton#chassisFwdBtn, QPushButton#chassisBwdBtn, QPushButton#chassisStopBtn {
    min-width: 58px; min-height: 28px; padding: 2px 4px;
}
QPushButton#chassisFwdBtn, QPushButton#chassisBwdBtn {
    background-color: #224b82; border-color: #3b72ba; color: #ffffff; font-weight: bold;
}
QPushButton#chassisFwdBtn:hover, QPushButton#chassisBwdBtn:hover {
    background-color: #2c5fa3;
}
QPushButton#chassisFwdBtn[active="true"], QPushButton#chassisBwdBtn[active="true"],
QPushButton#penUpSustainBtn[active="true"], QPushButton#penDownSustainBtn[active="true"],
QPushButton#cutCwSustainBtn[active="true"], QPushButton#cutCcwSustainBtn[active="true"] {
    background-color: #c87116; border-color: #f39c12; color: #ffffff; font-weight: bold;
}
QPushButton#chassisDriveClickBtn, QPushButton#chassisDriveHoldBtn {
    min-width: 58px; min-height: 22px; max-height: 24px; padding: 1px 4px; font-size: 11px;
}
QPushButton#chassisDriveClickBtn:checked, QPushButton#chassisDriveHoldBtn:checked {
    background-color: #145c63; border-color: #16a6ad; color: #f4ffff; font-weight: bold;
}
QPushButton#resetLayoutBtn {
    background-color: #2b354b; border-color: #465878; color: #cbd5e1;
    font-size: 11px; padding: 2px 6px; min-height: 22px;
}
QPushButton#gearBtn_drive, QPushButton#gearBtn_reverse, QPushButton#gearBtn_spin, QPushButton#gearBtn_joystick {
    padding: 2px 2px; font-size: 11px; min-height: 22px;
}
QLabel#chassisOdomLabel {
    font-family: Consolas, "Microsoft YaHei UI"; font-size: 11px; color: #49d5dc; font-weight: bold;
}
QProgressBar#chassisMoveProgressBar {
    background-color: #12122a; color: #e2e8f0; border: 1px solid #3a3a52;
    border-radius: 3px; text-align: center; min-height: 16px; max-height: 16px; font-size: 10px;
}
QProgressBar#chassisMoveProgressBar::chunk {
    background-color: #14a3a8; border-radius: 2px;
}
QPushButton#globalEmergencyStopBtn, QPushButton#chassisStopBtn,
QPushButton#penStopBtn, QPushButton#cutStopBtn {
    background-color: #8b2020; border-color: #dc3545; color: #ffffff; font-weight: bold;
}
QPushButton#globalEmergencyStopBtn:hover, QPushButton#chassisStopBtn:hover,
QPushButton#penStopBtn:hover, QPushButton#cutStopBtn:hover {
    background-color: #a02828;
}
QPushButton#zeroForceBtn, QPushButton#zeroTorqueBtn, QPushButton#zeroAllBtn,
QPushButton#penZeroPosBtn, QPushButton#cutZeroPosBtn,
QPushButton#penResetCurveBtn, QPushButton#cutResetCurveBtn {
    background-color: #6b5a1a; border-color: #d1aa00; color: #fff5bd; font-weight: bold;
}
QPushButton#overloadProtectBtn, QPushButton#parkInterlockBtn {
    background-color: #514523; border-color: #b68c28; color: #ffe8ab; font-weight: bold;
}
QPushButton#overloadProtectBtn:checked, QPushButton#parkInterlockBtn:checked {
    background-color: #1a5a3c; border-color: #28a745; color: #dbffe9;
}
QPushButton#penAcqBtn, QPushButton#cutAcqBtn {
    background-color: #145c63; border-color: #16a6ad; color: #f4ffff; font-weight: bold;
}
QPushButton#penAcqBtn:checked, QPushButton#cutAcqBtn:checked {
    background-color: #c87116; border-color: #f39c12; color: #ffffff;
}
QPushButton#penDownDistBtn, QPushButton#penUpDistBtn, QPushButton#penHomeBtn, QPushButton#penSaveBtn {
    background-color: #1a5a5a; border-color: #14a3a8; color: #f4ffff; font-weight: bold;
}
QPushButton#cutCwDistBtn, QPushButton#cutCcwDistBtn, QPushButton#cutHomeBtn, QPushButton#cutSaveBtn {
    background-color: #5a3a1a; border-color: #e67e22; color: #fff7eb; font-weight: bold;
}
QPushButton[tabBtn="true"]:checked {
    background-color: #145c63; border-color: #16a6ad; color: #f4ffff; font-weight: bold;
}
QPushButton#themeToggleBtn { background-color: #364558; border-color: #556a82; color: #e2e8f0; }
QPushButton#appExitBtn { background-color: #6b2a2a; border-color: #dc3545; color: #ffffff; }

QLabel#vxVal, QLabel#wzVal, QLabel#chassisVoltVal,
QLabel#penPosVal, QLabel#cutAngleVal {
    color: #49d5dc; font-family: Consolas, "Microsoft YaHei UI"; font-weight: bold; font-size: 13px;
}
QLabel#forceVal, QLabel#torqueVal {
    color: #f6b94e; font-family: Consolas, "Microsoft YaHei UI"; font-weight: bold; font-size: 13px;
}
QLabel#imuAccelVal, QLabel#imuGyroVal {
    color: #5eead4; font-family: Consolas, "Microsoft YaHei UI"; font-weight: bold; font-size: 10px;
}
QLabel#imuAttitudeVal {
    color: #c084fc; font-family: Consolas, "Microsoft YaHei UI"; font-weight: bold; font-size: 10px;
}
QLabel#vxNameLabel, QLabel#wzNameLabel, QLabel#voltNameLabel,
QLabel#penPosNameLabel, QLabel#cutAngleNameLabel, QLabel#forceNameLabel, QLabel#torqueNameLabel,
QLabel#imuAccelNameLabel, QLabel#imuGyroNameLabel, QLabel#imuAttitudeNameLabel {
    font-size: 11px; font-weight: normal; color: #9aa4be;
}
QLabel#vxUnit, QLabel#wzUnit, QLabel#penPosUnit, QLabel#cutAngleUnit, QLabel#forceUnit, QLabel#torqueUnit {
    font-size: 10px; font-weight: normal; color: #8c96b2;
}
QLabel#safetyFootNote { font-size: 11px; color: #f3c169; }
QLabel#brandTitleLabel { color: #14a3a8; font-weight: bold; font-size: 12px; }
QLabel#sampleStatsLabel, QLabel#chassisCounterCompact, QLabel#monitorStatusLabel { color: #9aa6b8; font-size: 11px; }
QLabel#visionTelemetryLabel, QLabel#visionReferenceLabel { font-size: 10px; }
QLabel#visionExtrinsicsLabel, QLabel#visionTargetReadoutLabel { font-size: 10.5px; font-family: Consolas, "Microsoft YaHei UI"; }
QGroupBox#visionGroup QPushButton { padding: 2px 5px; }
QPushButton#visionMoveTargetBtn { background-color: #197348; border-color: #2eb872; color: #ffffff; font-weight: bold; }
QPushButton#visionDetectBoardBtn, QPushButton#visionApplyTargetBtn { background-color: #1d4e6b; border-color: #2c88b8; color: #e6f6ff; }
QLabel#chassisTxHexLabel { font-family: Consolas; font-size: 11px; color: #9ec8ff; }
QPushButton#penDriveToggleBtn { background-color: #243447; border-color: #3e5b7a; color: #b8dcff; font-size: 11px; min-height: 20px; padding: 1px 6px; }
QPushButton#penDriveToggleBtn:checked { background-color: #145c63; border-color: #16a6ad; color: #ffffff; }
QPushButton#penDriveResetBtn { background-color: #463a28; border-color: #9e7e3a; color: #ffe8b3; font-size: 11px; min-height: 20px; padding: 1px 6px; }
QLabel#penDriveHintLabel { font-family: Consolas, "Microsoft YaHei UI"; font-size: 10px; color: #8ad8de; }
QLabel#penDriveHintLabel[highSpeed="true"] { color: #fbbf24; font-weight: bold; }
QLabel#penDriveNoteLabel { font-size: 10px; color: #8e9bb2; }

QLineEdit, QDoubleSpinBox, QSpinBox, QComboBox, QPlainTextEdit {
    background-color: #12122a; color: #e0e0e0; border: 1px solid #3a3a52;
    border-radius: 4px; padding: 2px 5px; font-size: 12px;
}
QLineEdit, QDoubleSpinBox, QSpinBox, QComboBox { min-height: 22px; }
QLineEdit:focus, QDoubleSpinBox:focus, QSpinBox:focus, QComboBox:hover { border-color: #14a3a8; }
QComboBox QAbstractItemView {
    background-color: #1c1c2e; color: #c8ccd4;
    selection-background-color: #14a3a8; selection-color: #ffffff; border: 1px solid #3a3a52;
}
QTableWidget {
    background-color: #12122a; alternate-background-color: #181834;
    color: #e6ebf5; gridline-color: #303250; border: 1px solid #3a3a52; font-size: 12px;
}
QTableWidget#motorTable, QTableWidget#sdoExtraTable {
    font-family: Consolas, "Microsoft YaHei UI"; font-size: 13px; font-weight: bold;
}
QTableWidget#visionRockTable { font-size: 11px; }
QHeaderView::section {
    background-color: #23233b; color: #5ce1e6; border: 1px solid #3a3a52;
    padding: 4px 3px; font-weight: bold; font-size: 12px;
}
QTableWidget#visionRockTable QHeaderView::section { font-size: 11px; padding: 2px 2px; }
QTableWidget#motorTable QHeaderView::section, QTableWidget#sdoExtraTable QHeaderView::section {
    font-size: 11px; padding: 3px 2px;
}
QScrollArea { border: none; background: transparent; }
QScrollBar:vertical { background: #1c1c2e; width: 7px; border-radius: 3px; }
QScrollBar::handle:vertical { background: #3a3a52; border-radius: 3px; min-height: 28px; }
QSplitter::handle { background: #2a2a40; }
QStatusBar { background-color: #151526; color: #a8b4c4; border-top: 1px solid #2e2e46; font-size: 12px; }
"""

LIGHT_STYLE = """
QMainWindow, QWidget { background-color: #eef2f6; color: #263442; font-family: "Microsoft YaHei UI", "Segoe UI Symbol", sans-serif; font-size: 12px; }
QGroupBox {
    background-color: #f8fafc; color: #263442; border: 1px solid #aebdca;
    border-radius: 5px; margin-top: 11px; padding-top: 9px; font-weight: bold; font-size: 12px;
}
QGroupBox::title { subcontrol-origin: margin; left: 10px; padding: 0 6px; color: #087f8c; }
QGroupBox#chassisGroup { border-color: #5d86b8; }
QGroupBox#penGroup { border-color: #6f9eaa; }
QGroupBox#cutGroup { border-color: #c29b68; }
QGroupBox#visionGroup, QGroupBox#rockResultGroup { border-color: #3f9c7e; }
QFrame#topHeaderFrame {
    background-color: #f8fafc;
    border: 1px solid #aebdca;
    border-radius: 5px;
}
QFrame#tileVx, QFrame#tileWz, QFrame#tileVolt, QFrame#tilePen, QFrame#tileCut, QFrame#tileForce, QFrame#tileTorque,
QFrame#tileImuAccel, QFrame#tileImuGyro, QFrame#tileImuAttitude {
    background-color: #ffffff;
    border: 1px solid #c6d2de;
    border-radius: 4px;
}
QLabel { color: #334454; background: transparent; }
QPushButton {
    background-color: #e1e8ef; color: #263442; border: 1px solid #aebdca;
    border-radius: 4px; padding: 3px 4px; min-height: 23px; font-size: 12px;
}
QPushButton:hover { background-color: #d2e4ea; border-color: #0796a3; }
QPushButton:pressed { background-color: #0796a3; color: #ffffff; }
QPushButton:disabled { background-color: #edf1f4; color: #9aa7b2; border-color: #d2dae1; }

QPushButton#chassisConnectBtn, QPushButton#penMotorConnectBtn, QPushButton#sensorConnectBtn,
QPushButton#imuConnectBtn, QPushButton#visionStartBtn, QPushButton#visionQuickStartBtn {
    background-color: #218c4e; border-color: #18723e; color: #ffffff; font-weight: bold;
}
QPushButton#chassisConnectBtn[connected="true"],
QPushButton#penMotorConnectBtn[connected="true"],
QPushButton#sensorConnectBtn[connected="true"],
QPushButton#imuConnectBtn[connected="true"],
QPushButton#visionStartBtn[running="true"],
QPushButton#visionQuickStartBtn[running="true"] {
    background-color: #b64242; border-color: #962f2f; color: #ffffff;
}
QPushButton#visionSaveBtn {
    background-color: #1f8a53; border-color: #166a3f; color: #ffffff; font-weight: bold;
}
QPushButton#connectAllBtn { background-color: #148c91; border-color: #08767b; color: #ffffff; font-weight: bold; }
QPushButton#connectAllBtn[connected="true"] { background-color: #b64242; border-color: #962f2f; color: #ffffff; }

QPushButton#chassisFwdDistBtn, QPushButton#chassisBwdDistBtn {
    background-color: #148c91; border-color: #08767b; color: #ffffff; font-weight: bold;
    min-width: 58px; min-height: 28px; padding: 2px 4px;
}
QPushButton#chassisZeroOdomBtn {
    background-color: #e0b51b; border-color: #b38c00; color: #302600; font-weight: bold;
    min-width: 58px; min-height: 28px; padding: 2px 4px;
}
QPushButton#chassisFwdBtn, QPushButton#chassisBwdBtn, QPushButton#chassisStopBtn {
    min-width: 58px; min-height: 28px; padding: 2px 4px;
}
QPushButton#chassisFwdBtn, QPushButton#chassisBwdBtn {
    background-color: #1d4ed8; border-color: #1e40af; color: #ffffff; font-weight: bold;
}
QPushButton#chassisFwdBtn[active="true"], QPushButton#chassisBwdBtn[active="true"],
QPushButton#penUpSustainBtn[active="true"], QPushButton#penDownSustainBtn[active="true"],
QPushButton#cutCwSustainBtn[active="true"], QPushButton#cutCcwSustainBtn[active="true"] {
    background-color: #c87116; border-color: #a85a0a; color: #ffffff; font-weight: bold;
}
QPushButton#chassisDriveClickBtn, QPushButton#chassisDriveHoldBtn {
    min-width: 58px; min-height: 22px; max-height: 24px; padding: 1px 4px; font-size: 11px;
}
QPushButton#chassisDriveClickBtn:checked, QPushButton#chassisDriveHoldBtn:checked {
    background-color: #148c91; border-color: #08767b; color: #ffffff; font-weight: bold;
}
QPushButton#resetLayoutBtn {
    background-color: #dde5ee; border-color: #9bb0c4; color: #263442;
    font-size: 11px; padding: 2px 6px; min-height: 22px;
}
QPushButton#gearBtn_drive, QPushButton#gearBtn_reverse, QPushButton#gearBtn_spin, QPushButton#gearBtn_joystick {
    padding: 2px 2px; font-size: 11px; min-height: 22px;
}
QLabel#chassisOdomLabel {
    font-family: Consolas, "Microsoft YaHei UI"; font-size: 11px; color: #087f8c; font-weight: bold;
}
QProgressBar#chassisMoveProgressBar {
    background-color: #ffffff; color: #1e2b36; border: 1px solid #aebdca;
    border-radius: 3px; text-align: center; min-height: 16px; max-height: 16px; font-size: 10px;
}
QProgressBar#chassisMoveProgressBar::chunk {
    background-color: #087f8c; border-radius: 2px;
}
QPushButton#globalEmergencyStopBtn, QPushButton#chassisStopBtn,
QPushButton#penStopBtn, QPushButton#cutStopBtn {
    background-color: #bd3434; border-color: #962424; color: #ffffff; font-weight: bold;
}
QPushButton#zeroForceBtn, QPushButton#zeroTorqueBtn, QPushButton#zeroAllBtn,
QPushButton#penZeroPosBtn, QPushButton#cutZeroPosBtn,
QPushButton#penResetCurveBtn, QPushButton#cutResetCurveBtn {
    background-color: #e0b51b; border-color: #b38c00; color: #302600; font-weight: bold;
}
QPushButton#overloadProtectBtn, QPushButton#parkInterlockBtn {
    background-color: #fff0c9; border-color: #b68c28; color: #6b4700; font-weight: bold;
}
QPushButton#overloadProtectBtn:checked, QPushButton#parkInterlockBtn:checked {
    background-color: #218c4e; border-color: #18723e; color: #ffffff;
}
QPushButton#penAcqBtn, QPushButton#cutAcqBtn {
    background-color: #148c91; border-color: #08767b; color: #ffffff; font-weight: bold;
}
QPushButton#penAcqBtn:checked, QPushButton#cutAcqBtn:checked {
    background-color: #c87116; border-color: #a85a0a; color: #ffffff;
}
QPushButton#penDownDistBtn, QPushButton#penUpDistBtn, QPushButton#penHomeBtn, QPushButton#penSaveBtn {
    background-color: #148c91; border-color: #08767b; color: #ffffff; font-weight: bold;
}
QPushButton#cutCwDistBtn, QPushButton#cutCcwDistBtn, QPushButton#cutHomeBtn, QPushButton#cutSaveBtn {
    background-color: #c87116; border-color: #a85a0a; color: #ffffff; font-weight: bold;
}
QPushButton[tabBtn="true"]:checked {
    background-color: #148c91; border-color: #08767b; color: #ffffff; font-weight: bold;
}
QPushButton#themeToggleBtn { background-color: #526579; border-color: #3e5062; color: #ffffff; }
QPushButton#appExitBtn { background-color: #b64242; border-color: #962f2f; color: #ffffff; }

QLabel#vxVal, QLabel#wzVal, QLabel#chassisVoltVal,
QLabel#penPosVal, QLabel#cutAngleVal {
    color: #087f8c; font-family: Consolas, "Microsoft YaHei UI"; font-weight: bold; font-size: 13px;
}
QLabel#forceVal, QLabel#torqueVal {
    color: #b45309; font-family: Consolas, "Microsoft YaHei UI"; font-weight: bold; font-size: 13px;
}
QLabel#imuAccelVal, QLabel#imuGyroVal {
    color: #0f766e; font-family: Consolas, "Microsoft YaHei UI"; font-weight: bold; font-size: 10px;
}
QLabel#imuAttitudeVal {
    color: #7e22ce; font-family: Consolas, "Microsoft YaHei UI"; font-weight: bold; font-size: 10px;
}
QLabel#vxNameLabel, QLabel#wzNameLabel, QLabel#voltNameLabel,
QLabel#penPosNameLabel, QLabel#cutAngleNameLabel, QLabel#forceNameLabel, QLabel#torqueNameLabel,
QLabel#imuAccelNameLabel, QLabel#imuGyroNameLabel, QLabel#imuAttitudeNameLabel {
    font-size: 11px; font-weight: normal; color: #526474;
}
QLabel#vxUnit, QLabel#wzUnit, QLabel#penPosUnit, QLabel#cutAngleUnit, QLabel#forceUnit, QLabel#torqueUnit {
    font-size: 10px; font-weight: normal; color: #5a6c7d;
}
QLabel#safetyFootNote { font-size: 11px; color: #9a5700; }
QLabel#brandTitleLabel { color: #087f8c; font-weight: bold; font-size: 12px; }
QLabel#sampleStatsLabel, QLabel#chassisCounterCompact, QLabel#monitorStatusLabel { color: #526474; font-size: 11px; }
QLabel#visionTelemetryLabel, QLabel#visionReferenceLabel { font-size: 10px; }
QLabel#visionExtrinsicsLabel, QLabel#visionTargetReadoutLabel { font-size: 10.5px; font-family: Consolas, "Microsoft YaHei UI"; }
QGroupBox#visionGroup QPushButton { padding: 2px 5px; }
QPushButton#visionMoveTargetBtn { background-color: #1f8a53; border-color: #166a3f; color: #ffffff; font-weight: bold; }
QPushButton#visionDetectBoardBtn, QPushButton#visionApplyTargetBtn { background-color: #d9eef8; border-color: #6ea8c9; color: #164863; }
QLabel#chassisTxHexLabel { font-family: Consolas; font-size: 11px; color: #1d4ed8; }
QPushButton#penDriveToggleBtn { background-color: #d9e6f2; border-color: #8aa8c4; color: #1f3c58; font-size: 11px; min-height: 20px; padding: 1px 6px; }
QPushButton#penDriveToggleBtn:checked { background-color: #148c91; border-color: #08767b; color: #ffffff; }
QPushButton#penDriveResetBtn { background-color: #f3e5c2; border-color: #b68c28; color: #5d3f00; font-size: 11px; min-height: 20px; padding: 1px 6px; }
QLabel#penDriveHintLabel { font-family: Consolas, "Microsoft YaHei UI"; font-size: 10px; color: #087f8c; }
QLabel#penDriveHintLabel[highSpeed="true"] { color: #b45309; font-weight: bold; }
QLabel#penDriveNoteLabel { font-size: 10px; color: #526474; }

QLineEdit, QDoubleSpinBox, QSpinBox, QComboBox, QPlainTextEdit {
    background-color: #ffffff; color: #1e2b36; border: 1px solid #aebdca;
    border-radius: 4px; padding: 2px 5px; font-size: 12px;
}
QLineEdit, QDoubleSpinBox, QSpinBox, QComboBox { min-height: 22px; }
QComboBox QAbstractItemView {
    background-color: #ffffff; color: #263442;
    selection-background-color: #0796a3; selection-color: #ffffff;
}
QTableWidget {
    background-color: #ffffff; alternate-background-color: #f1f5f9;
    color: #17212f; gridline-color: #cbd5e1; border: 1px solid #aebdca; font-size: 12px;
}
QTableWidget#motorTable, QTableWidget#sdoExtraTable {
    font-family: Consolas, "Microsoft YaHei UI"; font-size: 13px; font-weight: bold;
}
QTableWidget#visionRockTable { font-size: 11px; }
QHeaderView::section {
    background-color: #e2e8f0; color: #087f8c; border: 1px solid #cbd5e1;
    padding: 4px 3px; font-weight: bold; font-size: 12px;
}
QTableWidget#visionRockTable QHeaderView::section { font-size: 11px; padding: 2px 2px; }
QTableWidget#motorTable QHeaderView::section, QTableWidget#sdoExtraTable QHeaderView::section {
    font-size: 11px; padding: 3px 2px;
}
QScrollArea { border: none; background: transparent; }
QScrollBar:vertical { background: #e4eaf0; width: 7px; border-radius: 3px; }
QScrollBar::handle:vertical { background: #aebdca; border-radius: 3px; min-height: 28px; }
QSplitter::handle { background: #c4ced8; }
QStatusBar { background-color: #e4eaf0; color: #263442; border-top: 1px solid #c4ced8; font-size: 12px; }
"""


class MainWindow(QMainWindow):
    """融合车辆底盘与贯入剪切仪的主窗口。"""

    ports_refresh_requested = Signal()
    chassis_connect_requested = Signal(str)
    chassis_disconnect_requested = Signal()
    pen_motor_connect_requested = Signal(str)
    pen_motor_disconnect_requested = Signal()
    sensor_connect_requested = Signal()
    sensor_disconnect_requested = Signal()
    connect_all_requested = Signal()
    disconnect_all_requested = Signal()

    chassis_start_motion_requested = Signal(float, float, float, object)
    chassis_heartbeat_requested = Signal()
    chassis_stop_requested = Signal(str)
    chassis_steering_started = Signal(float, float, float)
    chassis_steering_changed = Signal(float, float, float)
    chassis_steering_released = Signal(str)
    chassis_continuous_drive_requested = Signal(int, float)
    chassis_hold_drive_requested = Signal(int, float)
    chassis_drive_mode_changed = Signal(str)
    chassis_distance_move_requested = Signal(float, float)
    chassis_zero_odom_requested = Signal()
    chassis_port_selected = Signal(str)
    pen_port_selected = Signal(str)
    sensor_port_selected = Signal(str)
    sensor_mode_changed = Signal(str)

    zero_force_requested = Signal()
    zero_torque_requested = Signal()
    zero_all_requested = Signal()
    overload_protection_toggled = Signal(bool)
    overload_limits_changed = Signal(float, float)
    park_interlock_toggled = Signal(bool)
    global_emergency_stop_requested = Signal()

    pen_up_distance_requested = Signal(float, float)
    pen_down_distance_requested = Signal(float, float)
    pen_up_sustain_requested = Signal(float)
    pen_down_sustain_requested = Signal(float)
    pen_stop_requested = Signal()
    pen_home_requested = Signal(float)
    pen_zero_position_requested = Signal()
    pen_drive_config_changed = Signal(dict)
    pen_acq_toggled = Signal(bool)
    pen_reset_curve_requested = Signal()
    pen_save_requested = Signal(str)

    cut_cw_distance_requested = Signal(float, float)
    cut_ccw_distance_requested = Signal(float, float)
    cut_cw_sustain_requested = Signal(float)
    cut_ccw_sustain_requested = Signal(float)
    cut_stop_requested = Signal()
    cut_home_requested = Signal(float)
    cut_zero_position_requested = Signal()
    cut_acq_toggled = Signal(bool)
    cut_reset_curve_requested = Signal()
    cut_save_requested = Signal(str)

    sensor_reset_curve_requested = Signal()

    vision_start_stop_requested = Signal()
    vision_select_roi_requested = Signal()
    vision_auto_roi_requested = Signal()
    vision_roi_selected = Signal(object)
    vision_save_requested = Signal()
    vision_extrinsics_loaded = Signal(dict)
    vision_extrinsics_error = Signal(str)
    vision_detect_board_requested = Signal()
    vision_target_point_clicked = Signal(float, float)
    vision_target_cleared = Signal()
    vision_rock_row_selected = Signal(int)
    vision_apply_target_displacement_requested = Signal(float)
    vision_move_to_target_requested = Signal(float)
    imu_connect_requested = Signal()
    imu_disconnect_requested = Signal()

    def __init__(self, settings_path: str | None = None) -> None:
        super().__init__()
        self._dark_theme = True
        self._chassis_connected = False
        self._pen_motor_connected = False
        self._sensor_connected = False
        self._imu_connected = False
        self._vision_running = False
        self._sensor_mode = SENSOR_MODE_RS485
        self._chassis_drive_mode = CHASSIS_DRIVE_MODE_CLICK
        self._sdo_frames_count = 0
        self.active_chassis_button: QPushButton | None = None
        self._held_chassis_linear_btn: QPushButton | None = None
        self._held_sustain_btns: dict[str, QPushButton | None] = {"pen": None, "cut": None}

        self._settings_path = settings_path or SETTINGS_PATH
        self._settings = QSettings(self._settings_path, QSettings.Format.IniFormat)
        self._func_tab_buttons: list[QPushButton] = []
        self._builtin_plot_buttons: list[QPushButton] = []
        self._plot_tab_buttons: list[QPushButton] = []
        self._bottom_tab_buttons: list[QPushButton] = []
        self._control_mode = "all"
        self._plot_view_mode = "coop"
        self._curve_visible = {"pen": True, "cut": True, "sensor": True}
        self._restoring_layout = False
        self._layout_save_timer = QTimer(self)
        self._layout_save_timer.setSingleShot(True)
        self._layout_save_timer.setInterval(250)
        self._layout_save_timer.timeout.connect(self.save_layout_settings)

        self._pen_points: list[tuple[float, float, float]] = []
        self._cut_points: list[tuple[float, float, float]] = []
        self._sensor_points: deque[tuple[float, float, float]] = deque(
            maxlen=SENSOR_HISTORY_SAMPLES
        )
        self._sensor_time_origin = time.monotonic()
        self._pen_plot_dirty = False
        self._cut_plot_dirty = False
        self._sensor_plot_dirty = False

        self._setup_ui_from_file()
        self._install_vision_panel()
        self._install_steering_wheel()
        self._setup_tables()
        self._embed_matplotlib()
        self._configure_compact_geometry()
        self._apply_style()
        self._connect_signals()
        self._init_state()

    def _find_child(self, name: str):
        return self.findChild(QWidget, name)

    def _setup_ui_from_file(self) -> None:
        loader = QUiLoader()
        widget = loader.load(UI_PATH, self)
        if widget is None:
            raise RuntimeError(f"无法加载 UI 文件: {UI_PATH}")
        self.setCentralWidget(widget)
        self.setWindowTitle("RoverStudio · 探测车与贯入仪融合总控系统")
        if os.path.isfile(ICON_PATH):
            icon = QIcon(ICON_PATH)
            self.setWindowIcon(icon)
            app = QApplication.instance()
            if app is not None:
                app.setWindowIcon(icon)

        logo_label = self._find_child("jluLogoLabel")
        if logo_label and os.path.isfile(LOGO_PATH):
            logo_label.setPixmap(
                QPixmap(LOGO_PATH).scaled(
                    20,
                    20,
                    Qt.AspectRatioMode.KeepAspectRatio,
                    Qt.TransformationMode.SmoothTransformation,
                )
            )

        self.resize(1680, 960)
        self.setMinimumSize(1060, 660)

        hidden_compat = self._find_child("hiddenCompatLabels")
        if hidden_compat is not None:
            hidden_compat.setVisible(False)

        splitter = self._find_child("mainSplitter")
        if splitter:
            splitter.setChildrenCollapsible(False)
            splitter.setStretchFactor(0, 0)
            splitter.setStretchFactor(1, 1)
            splitter.setSizes([418, 1486])

        left_splitter = self._find_child("leftColumnSplitter")
        if left_splitter is not None:
            left_splitter.setChildrenCollapsible(False)
            left_splitter.setMinimumWidth(404)
            left_splitter.setMaximumWidth(445)
            left_splitter.setStretchFactor(0, 74)
            left_splitter.setStretchFactor(1, 26)
            left_splitter.setSizes([755, 260])

        right_main_splitter = self._find_child("rightMainSplitter")
        if right_main_splitter:
            right_main_splitter.setChildrenCollapsible(False)
            right_main_splitter.setStretchFactor(0, 81)
            right_main_splitter.setStretchFactor(1, 19)
            right_main_splitter.setSizes([825, 190])

        upper_work_splitter = self._find_child("upperWorkSplitter")
        if upper_work_splitter is not None:
            upper_work_splitter.setChildrenCollapsible(False)
            upper_work_splitter.setStretchFactor(0, 57)
            upper_work_splitter.setStretchFactor(1, 43)
            upper_work_splitter.setSizes([845, 635])

        vision_host = self._find_child("visionTopHost")
        if vision_host is not None:
            vision_host.setMinimumHeight(260)

        curves_frame = self._find_child("curvesPanelFrame")
        if curves_frame is not None:
            curves_frame.setMinimumHeight(240)
            curves_frame.setMinimumWidth(260)

        curve_splitter = self._find_child("curvePairSplitter")
        if curve_splitter:
            curve_splitter.setChildrenCollapsible(False)
            curve_splitter.setStretchFactor(0, 1)
            curve_splitter.setStretchFactor(1, 1)
            curve_splitter.setStretchFactor(2, 1)
            curve_splitter.setSizes([400, 400, 260])

        self._fullscreen_shortcut = QShortcut(QKeySequence("F11"), self)
        self._fullscreen_shortcut.activated.connect(self.toggle_fullscreen)
        self._vision_save_shortcut = QShortcut(QKeySequence("F8"), self)
        self._vision_save_shortcut.setAutoRepeat(False)
        self._vision_save_shortcut.activated.connect(self._trigger_vision_save)

    def _install_vision_panel(self) -> None:
        self.vision_panel = VisionMeasurementPanel(self)
        placeholder = self._find_child("visionPanelPlaceholder")
        if placeholder is not None:
            layout = placeholder.parentWidget().layout()
            idx = layout.indexOf(placeholder)
            if idx >= 0:
                layout.removeWidget(placeholder)
                placeholder.hide()
                layout.insertWidget(idx, self.vision_panel, 1)

    def _install_steering_wheel(self) -> None:
        placeholder = self._find_child("steeringWheelPlaceholder")
        self.steering_wheel = SteeringWheelWidget(self)
        if placeholder is not None:
            layout = placeholder.parentWidget().layout()
            index = layout.indexOf(placeholder)
            if index >= 0:
                layout.removeWidget(placeholder)
                placeholder.hide()
                layout.insertWidget(index, self.steering_wheel, 11)
            pad_widget = self._find_child("chassisLinearPadWidget")
            if pad_widget is not None:
                pad_idx = layout.indexOf(pad_widget)
                if pad_idx >= 0:
                    layout.setStretch(pad_idx, 9)
        pad_grid = self.findChild(QGridLayout, "chassisLinearPadGrid")
        if pad_grid is not None:
            for col in range(2):
                pad_grid.setColumnStretch(col, 1)
        self._sync_steering_limits()

    def _setup_tables(self) -> None:
        self.motor_table = self._find_child("motorTable")
        self.monitor_status = self._find_child("monitorStatusLabel")
        self.sdo_extra_table = self._find_child("sdoExtraTable")
        self.log_edit = self._find_child("logEdit")
        self.log_edit.setMaximumBlockCount(200)

        self.motor_table.setRowCount(4)
        self.motor_table.setColumnCount(9)
        self.motor_table.setHorizontalHeaderLabels([
            "轮 / 节点", "位置(count)", "转速(rpm)", "电流(A)", "电压(V)",
            "温度(°C)", "状态字", "报警码", "数据状态",
        ])
        self.motor_table.verticalHeader().setVisible(False)
        self.motor_table.verticalHeader().setDefaultSectionSize(25)
        self.motor_table.setEditTriggers(QAbstractItemView.EditTrigger.NoEditTriggers)
        self.motor_table.setSelectionMode(QAbstractItemView.SelectionMode.NoSelection)
        self.motor_table.setAlternatingRowColors(True)
        motor_header = self.motor_table.horizontalHeader()
        motor_header.setMinimumSectionSize(68)
        for col in range(8):
            motor_header.setSectionResizeMode(col, QHeaderView.ResizeMode.Stretch)
        motor_header.setSectionResizeMode(8, QHeaderView.ResizeMode.ResizeToContents)

        self.sdo_extra_table.setRowCount(4)
        self.sdo_extra_table.setColumnCount(6)
        self.sdo_extra_table.setHorizontalHeaderLabels([
            "轮 / 节点", "PWM(%)", "工作模式", "目标速度(rpm)", "目标位置", "数字输入",
        ])
        self.sdo_extra_table.verticalHeader().setVisible(False)
        self.sdo_extra_table.verticalHeader().setDefaultSectionSize(28)
        self.sdo_extra_table.setEditTriggers(QAbstractItemView.EditTrigger.NoEditTriggers)
        self.sdo_extra_table.setSelectionMode(QAbstractItemView.SelectionMode.NoSelection)
        self.sdo_extra_table.setAlternatingRowColors(True)
        self.sdo_extra_table.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.Stretch)

        self.update_motor_monitoring({})

    def _embed_matplotlib(self) -> None:
        def style_axes(axes):
            axes.set_facecolor("#12122a")
            axes.grid(True, alpha=0.28, color="#3a3a52")
            axes.tick_params(colors="#a0a4b0", labelsize=8)
            for spine in axes.spines.values():
                spine.set_color("#3a3a52")

        def install_canvas(figure: Figure, placeholder_name: str) -> FigureCanvas:
            canvas = FigureCanvas(figure)
            canvas.setStyleSheet("background-color:#1c1c2e;")
            placeholder = self._find_child(placeholder_name)
            if placeholder is not None:
                layout = placeholder.parentWidget().layout()
                index = layout.indexOf(placeholder)
                if index >= 0:
                    layout.removeWidget(placeholder)
                    placeholder.hide()
                    layout.insertWidget(index, canvas, 1)
            return canvas

        self.figure_pen = Figure(
            figsize=(4.4, 2.8), dpi=100, facecolor="#1c1c2e", layout="constrained"
        )
        self.figure_pen.get_layout_engine().set(w_pad=0.04, h_pad=0.04)
        self.ax_pen = self.figure_pen.add_subplot(1, 1, 1)
        style_axes(self.ax_pen)
        self.ax_pen.yaxis.set_major_locator(MaxNLocator(nbins=4))
        self.ax_pen.set_xlabel("位移 Displacement (mm)", color="#a0a4b0", fontsize=8.5)
        self.ax_pen.set_ylabel("拉压力 Force (N)", color="#a0a4b0", fontsize=8.5)
        (self.line_pen,) = self.ax_pen.plot([], [], "#14a3a8", linewidth=1.6, label="贯入曲线")
        self.ax_pen.legend(
            loc="upper left", facecolor="#1c1c2e", edgecolor="#3a3a52", labelcolor="#c8ccd4", fontsize=8
        )
        self.canvas_pen = install_canvas(self.figure_pen, "penPlotPlaceholder")
        self._pen_renderer = XYCurvePlotRenderer(
            self.canvas_pen, self.ax_pen, self.line_pen, default_xlim=(-5.0, 85.0), default_ylim=(-2.0, 20.0)
        )

        self.figure_cut = Figure(
            figsize=(4.4, 2.8), dpi=100, facecolor="#1c1c2e", layout="constrained"
        )
        self.figure_cut.get_layout_engine().set(w_pad=0.04, h_pad=0.04)
        self.ax_cut = self.figure_cut.add_subplot(1, 1, 1)
        style_axes(self.ax_cut)
        self.ax_cut.yaxis.set_major_locator(MaxNLocator(nbins=4))
        self.ax_cut.set_xlabel("角位移 Angle (°)", color="#a0a4b0", fontsize=8.5)
        self.ax_cut.set_ylabel("扭矩 Torque (N·m)", color="#a0a4b0", fontsize=8.5)
        (self.line_cut,) = self.ax_cut.plot([], [], "#e67e22", linewidth=1.6, label="剪切曲线")
        self.ax_cut.legend(
            loc="upper left", facecolor="#1c1c2e", edgecolor="#3a3a52", labelcolor="#c8ccd4", fontsize=8
        )
        self.canvas_cut = install_canvas(self.figure_cut, "cutPlotPlaceholder")
        self._cut_renderer = XYCurvePlotRenderer(
            self.canvas_cut, self.ax_cut, self.line_cut, default_xlim=(-30.0, 190.0), default_ylim=(-0.5, 3.0)
        )

        self.figure_sensor = Figure(
            figsize=(4.4, 2.8), dpi=100, facecolor="#1c1c2e", layout="constrained"
        )
        self.figure_sensor.get_layout_engine().set(
            w_pad=0.04, h_pad=0.03, hspace=0.08, wspace=0.04
        )
        self.ax_sensor_f = self.figure_sensor.add_subplot(2, 1, 1)
        self.ax_sensor_t = self.figure_sensor.add_subplot(2, 1, 2, sharex=self.ax_sensor_f)
        for axes in (self.ax_sensor_f, self.ax_sensor_t):
            style_axes(axes)
            axes.yaxis.set_major_locator(MaxNLocator(nbins=3))
        self.ax_sensor_f.tick_params(labelbottom=False)
        self.ax_sensor_f.set_ylabel("力 F\n(N)", color="#a0a4b0", fontsize=8)
        self.ax_sensor_t.set_ylabel("扭矩 T\n(N·m)", color="#a0a4b0", fontsize=8)
        self.ax_sensor_t.set_xlabel("时间 Time (s)", color="#a0a4b0", fontsize=8.5)
        (self.line_sensor_f,) = self.ax_sensor_f.plot([], [], "#42a5f5", linewidth=1.4, label="Force (N)")
        (self.line_sensor_t,) = self.ax_sensor_t.plot([], [], "#ffa726", linewidth=1.4, label="Torque (N·m)")
        for axes in (self.ax_sensor_f, self.ax_sensor_t):
            axes.legend(
                loc="upper left", facecolor="#1c1c2e", edgecolor="#3a3a52", labelcolor="#c8ccd4", fontsize=8
            )
        self.canvas_sensor = install_canvas(self.figure_sensor, "sensorPlotPlaceholder")
        self._sensor_renderer = TimeSeriesPlotRenderer(
            self.canvas_sensor, self.ax_sensor_f, self.ax_sensor_t, self.line_sensor_f, self.line_sensor_t
        )

        self._render_timer = QTimer(self)
        self._render_timer.setInterval(RENDER_INTERVAL_MS)
        self._render_timer.timeout.connect(self._flush_dirty_plots)
        self._render_timer.start()

        self._hold_timer = QTimer(self)
        self._hold_timer.setInterval(50)
        self._hold_timer.timeout.connect(self._refresh_chassis_hold)
        self._hold_timer.start()

    def _configure_compact_geometry(self) -> None:
        left_splitter = self._find_child("leftColumnSplitter")
        if left_splitter is not None:
            left_splitter.setMinimumWidth(404)
            left_splitter.setMaximumWidth(445)
        scroll_area = self._find_child("controlScrollArea")
        if scroll_area is not None:
            scroll_area.setMinimumWidth(0)
            scroll_area.setMaximumWidth(16777215)

        stats_lbl = self._find_child("sampleStatsLabel")
        if stats_lbl is not None:
            stats_lbl.setSizePolicy(
                QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Preferred
            )
            stats_lbl.setAlignment(
                Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter
            )
        plot_tab_bar = self._find_child("plotTabBar")
        plot_tab_lay = plot_tab_bar.layout() if plot_tab_bar is not None else None
        if plot_tab_lay is not None:
            for idx in range(plot_tab_lay.count()):
                item = plot_tab_lay.itemAt(idx)
                w = item.widget() if item is not None else None
                if w is not None:
                    plot_tab_lay.setStretch(idx, 1 if w.objectName() == "sampleStatsLabel" else 0)
        for btn_name, btn_w in (
            ("plotCoopPageBtn", 78),
            ("plotSensorPageBtn", 84),
            ("plotAllCurvesBtn", 74),
        ):
            pbtn = self._find_child(btn_name)
            if pbtn is not None:
                pbtn.setMinimumWidth(btn_w)
                pbtn.setSizePolicy(QSizePolicy.Policy.Fixed, QSizePolicy.Policy.Fixed)

        for combo_name in ("chassisPortCombo", "penPortCombo", "sensorPortCombo"):
            combo = self._find_child(combo_name)
            if combo is not None:
                combo.setMinimumContentsLength(8)
                combo.setSizeAdjustPolicy(
                    QComboBox.SizeAdjustPolicy.AdjustToMinimumContentsLengthWithIcon
                )
                combo.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Fixed)
                combo.setMinimumWidth(72)
                popup_view = combo.view()
                if popup_view is not None:
                    popup_view.setMinimumWidth(340)

        sensor_target = self._find_child("sensorTargetWidget")
        if sensor_target is not None:
            sensor_target.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Fixed)
            sensor_target.setMinimumWidth(72)

        header = self._find_child("topHeaderFrame")
        top_row = header.layout() if header is not None else None
        if top_row is not None:
            for idx in range(top_row.count()):
                item = top_row.itemAt(idx)
                w = item.widget() if item is not None else None
                if w is not None:
                    if w.objectName() in ("chassisPortCombo", "penPortCombo", "sensorTargetWidget"):
                        top_row.setStretch(idx, 1)
                    else:
                        top_row.setStretch(idx, 0)

        for mode_btn_name, mode_w in (("sensorModeRs485Btn", 46), ("sensorModeDaqBtn", 54)):
            btn = self._find_child(mode_btn_name)
            if btn is not None:
                btn.setProperty("tabBtn", True)
                btn.setFixedWidth(mode_w)
                btn.setSizePolicy(QSizePolicy.Policy.Fixed, QSizePolicy.Policy.Fixed)

        sensor_name = self._find_child("sensorDeviceName")
        if sensor_name is not None:
            sensor_name.setToolTip("研华 USB-4716 (AI0 拉压力 / AI1 扭矩)")
            sensor_name.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)
            sensor_name.setMinimumWidth(72)

        for name in ("penSavePath", "cutSavePath"):
            path_edit = self._find_child(name)
            if path_edit is not None:
                path_edit.setMinimumWidth(90)

        for name in PARAM_WIDGETS:
            spin = self._find_child(name)
            if spin is not None:
                spin.setMinimumWidth(56)

        for name, width in (
            ("portsRefreshBtn", 44),
            ("connectAllBtn", 46),
            ("chassisConnectBtn", 46),
            ("penMotorConnectBtn", 46),
            ("sensorConnectBtn", 46),
            ("visionQuickStartBtn", 44),
            ("parkInterlockBtn", 66),
            ("overloadProtectBtn", 66),
            ("themeToggleBtn", 44),
            ("appExitBtn", 44),
            ("globalEmergencyStopBtn", 118),
        ):
            widget = self._find_child(name)
            if widget is not None:
                widget.setMinimumWidth(width)
                widget.setSizePolicy(QSizePolicy.Policy.Minimum, QSizePolicy.Policy.Fixed)

        for name, width in (
            ("zeroForceBtn", 46),
            ("zeroTorqueBtn", 46),
            ("zeroAllBtn", 62),
            ("penBrowseBtn", 28),
            ("cutBrowseBtn", 28),
            ("penFileName", 38),
            ("cutFileName", 38),
            ("penSaveBtn", 44),
            ("cutSaveBtn", 44),
            ("penPlotShowBtn", 40),
            ("penPlotHideBtn", 40),
            ("penPlotResetBtn", 40),
            ("cutPlotShowBtn", 40),
            ("cutPlotHideBtn", 40),
            ("cutPlotResetBtn", 40),
            ("sensorPlotShowBtn", 40),
            ("sensorPlotHideBtn", 40),
            ("sensorPlotResetBtn", 40),
            ("toggleSdoTableBtn", 84),
        ):
            widget = self._find_child(name)
            if widget is not None:
                widget.setFixedWidth(width)

        for name in ("vxVal", "wzVal", "penPosVal", "cutAngleVal", "forceVal", "torqueVal"):
            lbl = self._find_child(name)
            if lbl is not None:
                lbl.setMinimumWidth(0)

        for name, h in (("zeroForceBtn", 30), ("zeroTorqueBtn", 30), ("zeroAllBtn", 30)):
            zbtn = self._find_child(name)
            if zbtn is not None:
                zbtn.setFixedHeight(h)

        monitor_grp = self._find_child("monitorGroup")
        outer_lay = monitor_grp.layout() if monitor_grp is not None else None
        if outer_lay is not None:
            mon_lay = outer_lay.itemAt(0).layout() if outer_lay.count() > 0 else None
            if mon_lay is not None:
                for idx in range(mon_lay.count()):
                    item = mon_lay.itemAt(idx)
                    w = item.widget() if item is not None else None
                    if w is not None:
                        mon_lay.setStretch(idx, 1 if w.objectName().startswith("tile") else 0)
            imu_lay = outer_lay.itemAt(1).layout() if outer_lay.count() > 1 else None
            if imu_lay is not None:
                imu_stretches = {
                    "tileImuAccel": 4,
                    "tileImuGyro": 5,
                    "tileImuAttitude": 4,
                }
                for idx in range(imu_lay.count()):
                    item = imu_lay.itemAt(idx)
                    w = item.widget() if item is not None else None
                    if w is not None:
                        imu_lay.setStretch(idx, imu_stretches.get(w.objectName(), 0))

        imu_btn = self._find_child("imuConnectBtn")
        if imu_btn is not None:
            imu_btn.setMinimumWidth(48)
            imu_btn.setFixedHeight(30)
            imu_btn.setSizePolicy(QSizePolicy.Policy.Minimum, QSizePolicy.Policy.Fixed)

        for name in (
            "imuAccelNameLabel",
            "imuGyroNameLabel",
            "imuAttitudeNameLabel",
            "imuAccelVal",
            "imuGyroVal",
            "imuAttitudeVal",
        ):
            lbl = self._find_child(name)
            if lbl is not None:
                lbl.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Preferred)

        for name in (
            "modeAllBtn",
            "modeChassisBtn",
            "modePenBtn",
            "plotAllCurvesBtn",
            "plotCoopPageBtn",
            "plotSensorPageBtn",
            "bottomSdoPageBtn",
            "plotDiagPageBtn",
        ):
            btn = self._find_child(name)
            if btn is not None:
                btn.setProperty("tabBtn", True)

        self._mode_buttons = [
            self._find_child("modeAllBtn"),
            self._find_child("modeChassisBtn"),
            self._find_child("modePenBtn"),
        ]
        self._func_tab_buttons = list(self._mode_buttons)
        self._builtin_plot_buttons = [
            self._find_child("plotCoopPageBtn"),
            self._find_child("plotSensorPageBtn"),
            self._find_child("plotAllCurvesBtn"),
        ]
        self._plot_tab_buttons = []
        self._bottom_tab_buttons = [
            self._find_child("bottomSdoPageBtn"),
            self._find_child("plotDiagPageBtn"),
        ]
        self.chassis_buttons = [
            self._find_child("chassisFwdBtn"),
            self._find_child("chassisBwdBtn"),
        ]
        self.chassis_distance_buttons = [
            self._find_child("chassisFwdDistBtn"),
            self._find_child("chassisBwdDistBtn"),
        ]
        self._setup_pen_drive_controls()

    def _setup_pen_drive_controls(self) -> None:
        combo = self._find_child("penSubdivCombo")
        if combo is not None:
            if combo.count() == 0:
                for preset in PenetrationMotorController.SUBDIVISION_PRESETS:
                    combo.addItem(str(int(preset)), int(preset))
            combo.setMinimumContentsLength(5)
            combo.setSizeAdjustPolicy(
                QComboBox.SizeAdjustPolicy.AdjustToMinimumContentsLengthWithIcon
            )
            combo.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Fixed)
            combo.setMinimumWidth(58)
            idx = combo.findData(PEN_DRIVE_DEFAULTS["subdivision"])
            if idx >= 0:
                combo.setCurrentIndex(idx)

        for spin_name in (
            "penCurrentSpin",
            "penStartSpeedSpin",
            "penSettleMsSpin",
            "penAccTimeSpin",
            "penDecTimeSpin",
        ):
            spin = self._find_child(spin_name)
            if spin is not None:
                spin.setMinimumWidth(52)
                spin.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Fixed)

        grid = self.findChild(QGridLayout, "penDriveGrid")
        if grid is not None:
            grid.setColumnStretch(1, 1)
            grid.setColumnStretch(3, 1)

        for lbl_name in ("penDriveHintLabel", "penDriveNoteLabel"):
            lbl = self._find_child(lbl_name)
            if lbl is not None:
                sp = QSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Preferred)
                sp.setHorizontalStretch(1)
                lbl.setSizePolicy(sp)

        stored_ver = int(self._settings.value("pen_drive/profile_version", 0) or 0)
        if stored_ver < PEN_DRIVE_PROFILE_VERSION:
            legacy_match = True
            for _widget_name, ini_key, field in PEN_DRIVE_INI_MAP:
                saved = self._settings.value(ini_key, None)
                if saved is None:
                    legacy_match = False
                    break
                try:
                    if int(round(float(saved))) != _LEGACY_PEN_DRIVE_V1[field]:
                        legacy_match = False
                        break
                except (TypeError, ValueError):
                    legacy_match = False
                    break
            if legacy_match:
                self._save_pen_drive_settings(sync=True)

        toggle_row = self.findChild(QHBoxLayout, "penDriveToggleRow")
        if toggle_row is not None:
            toggle_row.setStretch(0, 0)
            toggle_row.setStretch(1, 1)

        foot_row = self.findChild(QHBoxLayout, "penDriveFootRow")
        if foot_row is not None:
            foot_row.setStretch(0, 1)
            foot_row.setStretch(1, 0)

        toggle_btn = self._find_child("penDriveToggleBtn")
        if toggle_btn is not None:
            toggle_btn.setChecked(False)
            toggle_btn.setText("驱动调优 ▼")
            toggle_btn.setMinimumWidth(84)
            toggle_btn.setSizePolicy(QSizePolicy.Policy.Fixed, QSizePolicy.Policy.Fixed)

        reset_btn = self._find_child("penDriveResetBtn")
        if reset_btn is not None:
            reset_btn.setMinimumWidth(68)
            reset_btn.setSizePolicy(QSizePolicy.Policy.Fixed, QSizePolicy.Policy.Fixed)

        drawer = self._find_child("penDriveDrawer")
        if drawer is not None:
            drawer.setVisible(False)

    def _apply_style(self) -> None:
        self.setStyleSheet(DARK_STYLE if self._dark_theme else LIGHT_STYLE)

    def _apply_plot_theme(self) -> None:
        colors = (
            {
                "figure": "#1c1c2e", "axes": "#12122a", "text": "#c8ccd4",
                "muted": "#a0a4b0", "grid": "#3a3a52", "legend": "#1c1c2e",
            }
            if self._dark_theme
            else {
                "figure": "#eef2f6", "axes": "#ffffff", "text": "#263442",
                "muted": "#526474", "grid": "#c6d0da", "legend": "#f8fafc",
            }
        )
        for renderer in (self._pen_renderer, self._cut_renderer, self._sensor_renderer):
            renderer.invalidate()
        for figure, axes_list, canvas in (
            (self.figure_pen, (self.ax_pen,), self.canvas_pen),
            (self.figure_cut, (self.ax_cut,), self.canvas_cut),
            (self.figure_sensor, (self.ax_sensor_f, self.ax_sensor_t), self.canvas_sensor),
        ):
            figure.set_facecolor(colors["figure"])
            for axes in axes_list:
                axes.set_facecolor(colors["axes"])
                axes.xaxis.label.set_color(colors["muted"])
                axes.yaxis.label.set_color(colors["muted"])
                axes.tick_params(colors=colors["muted"])
                axes.grid(True, alpha=0.32, color=colors["grid"])
                for spine in axes.spines.values():
                    spine.set_color(colors["grid"])
                legend = axes.get_legend()
                if legend is not None:
                    legend.get_frame().set_facecolor(colors["legend"])
                    legend.get_frame().set_edgecolor(colors["grid"])
                    for txt in legend.get_texts():
                        txt.set_color(colors["text"])
            canvas.setStyleSheet(f"background-color:{colors['figure']};")
            canvas.draw_idle()

    @Slot()
    def toggle_theme(self) -> None:
        self._dark_theme = not self._dark_theme
        self._apply_style()
        btn = self._find_child("themeToggleBtn")
        if btn is not None:
            btn.setText("主题")
        self.steering_wheel.set_theme(self._dark_theme)
        self.vision_panel.set_theme(self._dark_theme)
        self._apply_plot_theme()
        self._schedule_layout_save()

    @Slot()
    def toggle_fullscreen(self) -> None:
        if self.isFullScreen():
            self.showMaximized()
        else:
            self.showFullScreen()

    def _connect_signals(self) -> None:
        self._find_child("portsRefreshBtn").clicked.connect(self.ports_refresh_requested.emit)
        self._find_child("chassisPortCombo").activated.connect(
            lambda _idx: self.chassis_port_selected.emit(self.selected_chassis_port())
        )
        self._find_child("penPortCombo").activated.connect(
            lambda _idx: self.pen_port_selected.emit(self.selected_pen_port())
        )
        self._find_child("sensorPortCombo").activated.connect(
            lambda _idx: self.sensor_port_selected.emit(self.selected_sensor_port())
        )
        self._find_child("sensorModeRs485Btn").clicked.connect(
            lambda: self.set_sensor_mode(SENSOR_MODE_RS485)
        )
        self._find_child("sensorModeDaqBtn").clicked.connect(
            lambda: self.set_sensor_mode(SENSOR_MODE_DAQ)
        )
        self._find_child("chassisConnectBtn").clicked.connect(self._on_chassis_connect_clicked)
        self._find_child("penMotorConnectBtn").clicked.connect(self._on_pen_motor_connect_clicked)
        self._find_child("sensorConnectBtn").clicked.connect(self._on_sensor_connect_clicked)
        self._find_child("imuConnectBtn").clicked.connect(self._on_imu_connect_clicked)
        self._find_child("connectAllBtn").clicked.connect(self._on_connect_all_clicked)

        self._find_child("chassisSpeedSpin").valueChanged.connect(self._sync_steering_limits)
        self.steering_wheel.steering_started.connect(
            lambda vx, wz: self.chassis_steering_started.emit(
                vx, wz, DEFAULT_STEERING_DURATION_S
            )
        )
        self.steering_wheel.steering_changed.connect(
            lambda vx, wz: self.chassis_steering_changed.emit(
                vx, wz, DEFAULT_STEERING_DURATION_S
            )
        )
        self.steering_wheel.steering_released.connect(self.chassis_steering_released.emit)

        self._find_child("chassisFwdDistBtn").clicked.connect(
            lambda: self.chassis_distance_move_requested.emit(
                float(self.get_chassis_distance_mm()),
                float(self.get_chassis_speed_mm_s()),
            )
        )
        self._find_child("chassisBwdDistBtn").clicked.connect(
            lambda: self.chassis_distance_move_requested.emit(
                -float(self.get_chassis_distance_mm()),
                float(self.get_chassis_speed_mm_s()),
            )
        )
        self._find_child("chassisZeroOdomBtn").clicked.connect(
            self.chassis_zero_odom_requested.emit
        )

        click_mode_btn = self._find_child("chassisDriveClickBtn")
        if click_mode_btn is not None:
            click_mode_btn.clicked.connect(
                lambda: self.set_chassis_drive_mode(
                    CHASSIS_DRIVE_MODE_CLICK, persist=True, emit_signal=True
                )
            )
        hold_mode_btn = self._find_child("chassisDriveHoldBtn")
        if hold_mode_btn is not None:
            hold_mode_btn.clicked.connect(
                lambda: self.set_chassis_drive_mode(
                    CHASSIS_DRIVE_MODE_HOLD, persist=True, emit_signal=True
                )
            )

        for btn, direction in (
            (self._find_child("chassisFwdBtn"), 1),
            (self._find_child("chassisBwdBtn"), -1),
        ):
            if btn is None:
                continue
            btn.setAutoRepeat(False)
            btn.clicked.connect(lambda _checked=False, d=direction: self._on_chassis_linear_clicked(d))
            btn.pressed.connect(
                lambda b=btn, d=direction: self._on_chassis_linear_pressed(b, d)
            )
            btn.released.connect(self._on_chassis_linear_released)

        self._find_child("chassisStopBtn").clicked.connect(
            lambda: self._request_chassis_stop("已请求底盘停止；请观察实车确认")
        )

        self._find_child("zeroForceBtn").clicked.connect(self.zero_force_requested.emit)
        self._find_child("zeroTorqueBtn").clicked.connect(self.zero_torque_requested.emit)
        self._find_child("zeroAllBtn").clicked.connect(self.zero_all_requested.emit)
        self._find_child("overloadProtectBtn").toggled.connect(self._on_overload_toggled)
        self._find_child("parkInterlockBtn").toggled.connect(self._on_park_interlock_toggled)
        self._find_child("globalEmergencyStopBtn").clicked.connect(self._trigger_global_emergency_stop)

        self._find_child("penForceLimitSpin").valueChanged.connect(self._emit_limits_changed)
        self._find_child("cutTorqueLimitSpin").valueChanged.connect(self._emit_limits_changed)

        self._find_child("penUpDistBtn").clicked.connect(
            lambda: self.pen_up_distance_requested.emit(
                self._find_child("penSpeedSpin").value(),
                self._find_child("penDistSpin").value(),
            )
        )
        self._find_child("penDownDistBtn").clicked.connect(
            lambda: self.pen_down_distance_requested.emit(
                self._find_child("penSpeedSpin").value(),
                self._find_child("penDistSpin").value(),
            )
        )
        for btn_name, sig in (
            ("penUpSustainBtn", self.pen_up_sustain_requested),
            ("penDownSustainBtn", self.pen_down_sustain_requested),
        ):
            sbtn = self._find_child(btn_name)
            if sbtn is not None:
                sbtn.setAutoRepeat(False)
                sbtn.pressed.connect(
                    lambda b=sbtn, s=sig: self._on_sustain_pressed("pen", b, s)
                )
                sbtn.released.connect(lambda: self._release_sustain("pen"))
        self._find_child("penStopBtn").clicked.connect(self._on_pen_stop_clicked)
        self._find_child("penHomeBtn").clicked.connect(
            lambda: self.pen_home_requested.emit(self._find_child("penSpeedSpin").value())
        )
        self._find_child("penZeroPosBtn").clicked.connect(self.pen_zero_position_requested.emit)
        drive_toggle = self._find_child("penDriveToggleBtn")
        if drive_toggle is not None:
            drive_toggle.toggled.connect(self._on_pen_drive_toggled)
        drive_reset = self._find_child("penDriveResetBtn")
        if drive_reset is not None:
            drive_reset.clicked.connect(self.reset_pen_drive_defaults)
        pen_speed_spin = self._find_child("penSpeedSpin")
        if pen_speed_spin is not None:
            pen_speed_spin.valueChanged.connect(lambda _v: self._update_pen_drive_hint())
        self._find_child("penAcqBtn").toggled.connect(self._on_pen_acq_toggled)
        self._find_child("penResetCurveBtn").clicked.connect(self.pen_reset_curve_requested.emit)
        self._find_child("penBrowseBtn").clicked.connect(lambda: self._browse_save_dir("pen"))
        self._find_child("penSaveBtn").clicked.connect(lambda: self._emit_save_request("pen"))

        self._find_child("cutCwDistBtn").clicked.connect(
            lambda: self.cut_cw_distance_requested.emit(
                self._find_child("cutSpeedSpin").value(),
                self._find_child("cutAngleSpin").value(),
            )
        )
        self._find_child("cutCcwDistBtn").clicked.connect(
            lambda: self.cut_ccw_distance_requested.emit(
                self._find_child("cutSpeedSpin").value(),
                self._find_child("cutAngleSpin").value(),
            )
        )
        for btn_name, sig in (
            ("cutCwSustainBtn", self.cut_cw_sustain_requested),
            ("cutCcwSustainBtn", self.cut_ccw_sustain_requested),
        ):
            sbtn = self._find_child(btn_name)
            if sbtn is not None:
                sbtn.setAutoRepeat(False)
                sbtn.pressed.connect(
                    lambda b=sbtn, s=sig: self._on_sustain_pressed("cut", b, s)
                )
                sbtn.released.connect(lambda: self._release_sustain("cut"))
        self._find_child("cutStopBtn").clicked.connect(self._on_cut_stop_clicked)
        self._find_child("cutHomeBtn").clicked.connect(
            lambda: self.cut_home_requested.emit(self._find_child("cutSpeedSpin").value())
        )
        self._find_child("cutZeroPosBtn").clicked.connect(self.cut_zero_position_requested.emit)
        self._find_child("cutAcqBtn").toggled.connect(self._on_cut_acq_toggled)
        self._find_child("cutResetCurveBtn").clicked.connect(self.cut_reset_curve_requested.emit)
        self._find_child("cutBrowseBtn").clicked.connect(lambda: self._browse_save_dir("cut"))
        self._find_child("cutSaveBtn").clicked.connect(lambda: self._emit_save_request("cut"))

        self._find_child("penPlotShowBtn").clicked.connect(lambda: self.set_curve_visible("pen", True))
        self._find_child("penPlotHideBtn").clicked.connect(lambda: self.set_curve_visible("pen", False))
        self._find_child("penPlotResetBtn").clicked.connect(self.pen_reset_curve_requested.emit)
        self._find_child("cutPlotShowBtn").clicked.connect(lambda: self.set_curve_visible("cut", True))
        self._find_child("cutPlotHideBtn").clicked.connect(lambda: self.set_curve_visible("cut", False))
        self._find_child("cutPlotResetBtn").clicked.connect(self.cut_reset_curve_requested.emit)
        self._find_child("sensorPlotShowBtn").clicked.connect(lambda: self.set_curve_visible("sensor", True))
        self._find_child("sensorPlotHideBtn").clicked.connect(lambda: self.set_curve_visible("sensor", False))
        self._find_child("sensorPlotResetBtn").clicked.connect(self.sensor_reset_curve_requested.emit)

        self._find_child("modeAllBtn").clicked.connect(lambda: self.set_control_mode("all"))
        self._find_child("modeChassisBtn").clicked.connect(lambda: self.set_control_mode("chassis"))
        self._find_child("modePenBtn").clicked.connect(lambda: self.set_control_mode("pen"))
        reset_layout_btn = self._find_child("resetLayoutBtn")
        if reset_layout_btn is not None:
            reset_layout_btn.setMinimumWidth(58)
            reset_layout_btn.setSizePolicy(QSizePolicy.Policy.Fixed, QSizePolicy.Policy.Fixed)
            reset_layout_btn.clicked.connect(self.reset_layout_to_default)
        self._find_child("toggleSdoTableBtn").toggled.connect(self._on_toggle_sdo_table)

        self._find_child("plotAllCurvesBtn").clicked.connect(lambda: self.set_plot_view_mode("all"))
        self._find_child("plotCoopPageBtn").clicked.connect(lambda: self.set_plot_view_mode("coop"))
        self._find_child("plotSensorPageBtn").clicked.connect(lambda: self.set_plot_view_mode("sensor"))
        self._find_child("plotStackedWidget").currentChanged.connect(self._on_plot_page_changed)

        self._find_child("bottomSdoPageBtn").clicked.connect(lambda: self._activate_bottom_tab(0))
        self._find_child("plotDiagPageBtn").clicked.connect(lambda: self._activate_bottom_tab(1))
        self._find_child("bottomStackedWidget").currentChanged.connect(self._on_bottom_page_changed)

        self._find_child("visionQuickStartBtn").clicked.connect(self.vision_start_stop_requested.emit)
        self.vision_panel.start_stop_requested.connect(self.vision_start_stop_requested.emit)
        self.vision_panel.select_roi_requested.connect(self.vision_select_roi_requested.emit)
        self.vision_panel.auto_roi_requested.connect(self.vision_auto_roi_requested.emit)
        self.vision_panel.roi_selected.connect(self.vision_roi_selected.emit)
        self.vision_panel.save_current_requested.connect(self._trigger_vision_save)
        self.vision_panel.config_changed.connect(self._save_vision_settings)
        self.vision_panel.extrinsics_loaded.connect(self.vision_extrinsics_loaded.emit)
        self.vision_panel.extrinsics_error.connect(self.vision_extrinsics_error.emit)
        self.vision_panel.detect_board_requested.connect(self.vision_detect_board_requested.emit)
        self.vision_panel.target_point_clicked.connect(self.vision_target_point_clicked.emit)
        self.vision_panel.target_cleared.connect(self.vision_target_cleared.emit)
        self.vision_panel.rock_row_selected.connect(self.vision_rock_row_selected.emit)
        self.vision_panel.apply_target_displacement_requested.connect(
            self.vision_apply_target_displacement_requested.emit
        )
        self.vision_panel.move_to_target_requested.connect(
            self.vision_move_to_target_requested.emit
        )

        self._find_child("themeToggleBtn").clicked.connect(self.toggle_theme)
        self._find_child("appExitBtn").clicked.connect(self.close)
        self.vision_panel.params_toggle_btn.toggled.connect(lambda _v: self._schedule_layout_save())

    def _init_state(self) -> None:
        desktop = (
            QStandardPaths.writableLocation(QStandardPaths.StandardLocation.DesktopLocation)
            or os.path.expanduser("~")
        )
        for prefix in ("pen", "cut"):
            self._find_child(f"{prefix}SavePath").setText(desktop)

        restored_layout = self._load_settings()
        for name in PARAM_WIDGETS:
            widget = self._find_child(name)
            if widget is not None:
                widget.valueChanged.connect(
                    lambda value, key=name: self._save_setting(f"params/{key}", float(value))
                )
        for name in PATH_WIDGETS:
            widget = self._find_child(name)
            if widget is not None:
                widget.textChanged.connect(
                    lambda text, key=name: self._save_setting(f"paths/{key}", str(text))
                )
        for widget_name, _ini_key, _field in PEN_DRIVE_INI_MAP:
            widget = self._find_child(widget_name)
            if widget is None:
                continue
            if isinstance(widget, QComboBox):
                widget.currentIndexChanged.connect(lambda _idx: self._on_pen_drive_param_changed())
            else:
                widget.valueChanged.connect(lambda _val: self._on_pen_drive_param_changed())
        self._update_pen_drive_hint()

        app = QApplication.instance()
        if app is not None:
            app.installEventFilter(self)

        self.set_chassis_connected(False)
        self.set_pen_motor_connected(False)
        self.set_sensor_connected(False)
        self.set_imu_connected(False)
        self.set_vision_running(False)
        if not restored_layout:
            self.set_plot_view_mode("coop")
        self.clear_chassis_readouts()
        self.clear_pen_readouts()
        self.clear_sensor_readouts()
        self.clear_imu_readouts()
        self._connect_layout_tracking()
        self.append_log("融合总控就绪：底盘、贯入剪切、传感器与 D455F 视觉均待命，Space/Esc 急停，F8 存图。")
        self.statusBar().showMessage(
            "就绪 · 方案 A（左栏操控+日志 · 中栏物理量/D455F分割流/识别结果 · 右栏贯剪/50Hz/三图 · 底部四轮SDO · Space急停/F8存图）"
        )

    def _named_splitters(self) -> list[tuple[str, QSplitter]]:
        pairs: list[tuple[str, QSplitter]] = []
        for name in (
            "mainSplitter",
            "leftColumnSplitter",
            "rightMainSplitter",
            "upperWorkSplitter",
            "curvePairSplitter",
        ):
            sp = self._find_child(name)
            if isinstance(sp, QSplitter):
                pairs.append((name, sp))
        vp = getattr(self, "vision_panel", None)
        if vp is not None and isinstance(getattr(vp, "body_splitter", None), QSplitter):
            pairs.append(("visionBodySplitter", vp.body_splitter))
        return pairs

    def _connect_layout_tracking(self) -> None:
        for _name, splitter in self._named_splitters():
            splitter.splitterMoved.connect(lambda _pos, _idx: self._schedule_layout_save())

    def _schedule_layout_save(self) -> None:
        if self._restoring_layout:
            return
        self._layout_save_timer.start()

    def resizeEvent(self, event) -> None:
        super().resizeEvent(event)
        if hasattr(self, "_layout_save_timer") and not self._restoring_layout:
            self._schedule_layout_save()

    def save_layout_settings(self, *, sync: bool = True) -> None:
        """Persist current window size, splitter ratios, theme, modes, and drawers."""
        if self._restoring_layout:
            return
        s = self._settings
        s.setValue("layout/version", LAYOUT_SETTINGS_VERSION)
        s.setValue("layout/geometry", bytes(self.saveGeometry().toBase64()).decode("ascii"))
        s.setValue("layout/width", int(self.width()))
        s.setValue("layout/height", int(self.height()))
        s.setValue("layout/maximized", bool(self.isMaximized()))
        s.setValue("layout/dark_theme", bool(self._dark_theme))
        s.setValue("layout/control_mode", str(self._control_mode))
        s.setValue("layout/plot_view_mode", str(self._plot_view_mode))
        bottom_stack = self._find_child("bottomStackedWidget")
        s.setValue(
            "layout/bottom_tab_index",
            int(bottom_stack.currentIndex()) if bottom_stack is not None else 0,
        )
        toggle_sdo = self._find_child("toggleSdoTableBtn")
        s.setValue("layout/sdo_collapsed", bool(toggle_sdo.isChecked()) if toggle_sdo is not None else False)
        pen_toggle = self._find_child("penDriveToggleBtn")
        s.setValue(
            "layout/pen_drive_expanded",
            bool(pen_toggle.isChecked()) if pen_toggle is not None else False,
        )
        s.setValue(
            "layout/vision_params_expanded",
            bool(self.vision_panel.params_toggle_btn.isChecked()),
        )
        for which in ("pen", "cut", "sensor"):
            s.setValue(f"layout/curve_visible_{which}", bool(self._curve_visible.get(which, True)))
        for name, splitter in self._named_splitters():
            sizes = [int(v) for v in splitter.sizes()]
            if sum(sizes) > 0:
                s.setValue(f"layout/splitter_{name}", json.dumps(sizes))
        if sync:
            s.sync()

    def _apply_validated_splitter_sizes(self, name: str, splitter: QSplitter, vals: list[int]) -> None:
        if len(vals) != splitter.count() or sum(vals) <= 0:
            return
        if name == "curvePairSplitter":
            visible_indices = [
                idx
                for idx, grp_name in enumerate(("penPlotGroup", "cutPlotGroup", "sensorPlotGroup"))
                if (w := self._find_child(grp_name)) is not None and not w.isHidden()
            ]
            if any(idx < len(vals) and vals[idx] <= 0 for idx in visible_indices):
                return
        splitter.setSizes(vals)

    def _restore_layout_settings(self) -> bool:
        s = self._settings
        stored_ver = int(s.value("layout/version", 0) or 0)
        if stored_ver < LAYOUT_SETTINGS_VERSION:
            return False

        self._restoring_layout = True
        try:
            saved_dark = _parse_bool(s.value("layout/dark_theme", None), self._dark_theme)
            if saved_dark != self._dark_theme:
                self._dark_theme = saved_dark
                self._apply_style()
                self.steering_wheel.set_theme(self._dark_theme)
                self.vision_panel.set_theme(self._dark_theme)
                self._apply_plot_theme()

            geom_b64 = str(s.value("layout/geometry", "") or "").strip()
            if geom_b64:
                try:
                    raw_geom = QByteArray.fromBase64(geom_b64.encode("ascii"))
                    if not raw_geom.isEmpty():
                        self.restoreGeometry(raw_geom)
                except Exception:
                    pass

            saved_w = s.value("layout/width", None)
            saved_h = s.value("layout/height", None)
            if saved_w is not None and saved_h is not None:
                try:
                    rw = max(self.minimumWidth(), int(round(float(saved_w))))
                    rh = max(self.minimumHeight(), int(round(float(saved_h))))
                    if not _parse_bool(s.value("layout/maximized", False), False):
                        self.resize(rw, rh)
                except (TypeError, ValueError):
                    pass

            # Keep restored window inside available screen bounds when geometry was saved offscreen
            app = QApplication.instance()
            screens = app.screens() if app is not None else []
            if screens:
                fg = self.frameGeometry()
                if not any(sc.availableGeometry().intersects(fg) for sc in screens):
                    avail = screens[0].availableGeometry()
                    w = min(max(self.minimumWidth(), self.width()), avail.width())
                    h = min(max(self.minimumHeight(), self.height()), avail.height())
                    self.resize(w, h)
                    self.move(
                        avail.x() + max(0, (avail.width() - w) // 2),
                        avail.y() + max(0, (avail.height() - h) // 2),
                    )

            ctrl_mode = str(s.value("layout/control_mode", "all") or "all")
            self.set_control_mode(ctrl_mode if ctrl_mode in ("all", "chassis", "pen") else "all")

            plot_mode = str(s.value("layout/plot_view_mode", "coop") or "coop")
            self.set_plot_view_mode(plot_mode if plot_mode in ("all", "coop", "sensor") else "coop")

            for which in ("pen", "cut", "sensor"):
                vis = _parse_bool(s.value(f"layout/curve_visible_{which}", True), True)
                self.set_curve_visible(which, vis)

            try:
                btab = int(s.value("layout/bottom_tab_index", 0) or 0)
            except (TypeError, ValueError):
                btab = 0
            btab = max(0, min(1, btab))
            bottom_stack = self._find_child("bottomStackedWidget")
            if bottom_stack is not None:
                bottom_stack.setCurrentIndex(btab)

            sdo_collapsed = _parse_bool(s.value("layout/sdo_collapsed", False), False)
            toggle_sdo = self._find_child("toggleSdoTableBtn")
            if toggle_sdo is not None:
                toggle_sdo.setChecked(sdo_collapsed)
                self._on_toggle_sdo_table(sdo_collapsed)

            pen_exp = _parse_bool(s.value("layout/pen_drive_expanded", False), False)
            pen_toggle = self._find_child("penDriveToggleBtn")
            if pen_toggle is not None:
                pen_toggle.setChecked(pen_exp)
                self._on_pen_drive_toggled(pen_exp)

            vis_exp = _parse_bool(s.value("layout/vision_params_expanded", False), False)
            self.vision_panel.params_toggle_btn.setChecked(vis_exp)
            self.vision_panel._on_params_toggled(vis_exp)

            for name, splitter in self._named_splitters():
                raw_sizes = s.value(f"layout/splitter_{name}", None)
                if not raw_sizes:
                    continue
                try:
                    parsed = json.loads(str(raw_sizes))
                    if isinstance(parsed, list):
                        vals = [max(0, int(v)) for v in parsed]
                        self._apply_validated_splitter_sizes(name, splitter, vals)
                except (TypeError, ValueError, json.JSONDecodeError):
                    pass
            return True
        finally:
            self._restoring_layout = False

    @Slot()
    def reset_layout_to_default(self) -> None:
        """Restore default window size, splitter ratios, panel modes, and drawers."""
        self._restoring_layout = True
        try:
            if self.isFullScreen() or self.isMaximized():
                self.showNormal()
            self.resize(*DEFAULT_WINDOW_SIZE)
            if not self._dark_theme:
                self._dark_theme = True
                self._apply_style()
                self.steering_wheel.set_theme(True)
                self.vision_panel.set_theme(True)
                self._apply_plot_theme()
            self.set_control_mode("all")
            self.set_plot_view_mode("coop")
            for which in ("pen", "cut", "sensor"):
                self.set_curve_visible(which, True)
            bottom_stack = self._find_child("bottomStackedWidget")
            if bottom_stack is not None:
                bottom_stack.setCurrentIndex(0)
            toggle_sdo = self._find_child("toggleSdoTableBtn")
            if toggle_sdo is not None:
                toggle_sdo.setChecked(False)
                self._on_toggle_sdo_table(False)
            pen_toggle = self._find_child("penDriveToggleBtn")
            if pen_toggle is not None:
                pen_toggle.setChecked(False)
                self._on_pen_drive_toggled(False)
            self.vision_panel.params_toggle_btn.setChecked(False)
            self.vision_panel._on_params_toggled(False)
            for name, splitter in self._named_splitters():
                default_vals = DEFAULT_SPLITTER_SIZES.get(name)
                if default_vals and len(default_vals) == splitter.count():
                    splitter.setSizes(list(default_vals))
        finally:
            self._restoring_layout = False
        self.save_layout_settings(sync=True)
        self.append_log("已恢复默认界面布局并记录。")
        self.statusBar().showMessage("已恢复默认界面布局", 2500)

    def _load_settings(self) -> bool:
        for name in PARAM_WIDGETS:
            widget = self._find_child(name)
            if widget is None:
                continue
            saved = self._settings.value(f"params/{name}", None)
            if saved is not None:
                try:
                    val = float(saved)
                    if name == "chassisSpeedSpin" and 0.0 < val <= 0.25:
                        # Migrate legacy INI speeds saved in m/s (e.g. 0.035) to mm/s (35.0)
                        val = round(val * 1000.0, 1)
                        self._settings.setValue("params/chassisSpeedSpin", val)
                    widget.setValue(val)
                    if abs(float(widget.value()) - val) > 1e-6:
                        self._settings.setValue(f"params/{name}", float(widget.value()))
                except (TypeError, ValueError):
                    pass
        for name in PATH_WIDGETS:
            widget = self._find_child(name)
            if widget is None:
                continue
            saved = self._settings.value(f"paths/{name}", None)
            if saved:
                widget.setText(str(saved))
        saved_sensor_mode = str(
            self._settings.value("sensor/mode", SENSOR_MODE_RS485) or SENSOR_MODE_RS485
        )
        self.set_sensor_mode(saved_sensor_mode, persist=False)
        saved_drive_mode = str(
            self._settings.value("chassis/drive_mode", CHASSIS_DRIVE_MODE_CLICK)
            or CHASSIS_DRIVE_MODE_CLICK
        )
        self.set_chassis_drive_mode(saved_drive_mode, persist=False, emit_signal=False)

        for widget_name, ini_key, _field in PEN_DRIVE_INI_MAP:
            widget = self._find_child(widget_name)
            if widget is None:
                continue
            saved = self._settings.value(ini_key, None)
            if saved is None:
                continue
            try:
                val = int(round(float(saved)))
            except (TypeError, ValueError):
                continue
            if isinstance(widget, QComboBox):
                idx = widget.findData(val)
                if idx >= 0:
                    widget.setCurrentIndex(idx)
                elif 200 <= val <= 51200:
                    widget.addItem(str(val), val)
                    widget.setCurrentIndex(widget.count() - 1)
            else:
                widget.setValue(val)

        vision_cfg: dict = {}
        if self._settings.value("vision/model", None):
            vision_cfg["model"] = str(self._settings.value("vision/model"))
        if self._settings.value("vision/conf", None) is not None:
            vision_cfg["conf"] = self._settings.value("vision/conf")
        if self._settings.value("vision/emitter", None):
            vision_cfg["emitter"] = str(self._settings.value("vision/emitter"))
        if self._settings.value("vision/near_range", None) is not None:
            vision_cfg["near_range"] = _parse_bool(self._settings.value("vision/near_range"), False)
        if self._settings.value("vision/sparse_enhancement", None) is not None:
            vision_cfg["sparse_enhancement"] = _parse_bool(
                self._settings.value("vision/sparse_enhancement"), True
            )
        if self._settings.value("vision/output", None):
            vision_cfg["output"] = str(self._settings.value("vision/output"))
        if self._settings.value("vision/link_context", None) is not None:
            vision_cfg["link_context"] = _parse_bool(
                self._settings.value("vision/link_context"), True
            )
        if self._settings.value("vision/calib_yaml", None):
            saved_calib = str(self._settings.value("vision/calib_yaml"))
            if os.path.isfile(saved_calib):
                vision_cfg["calib_yaml"] = saved_calib
        if vision_cfg:
            self.vision_panel.apply_config(vision_cfg)
        self.vision_panel.load_extrinsics_yaml(emit_signal=False)
        self.vision_panel.set_view_mode("seg")
        return self._restore_layout_settings()

    def _save_vision_settings(self) -> None:
        cfg = self.vision_panel.get_config()
        self._settings.setValue("vision/model", cfg["model"])
        self._settings.setValue("vision/conf", float(cfg["conf"]))
        self._settings.setValue("vision/emitter", cfg["emitter"])
        self._settings.setValue("vision/near_range", bool(cfg["near_range"]))
        self._settings.setValue("vision/sparse_enhancement", bool(cfg["sparse_enhancement"]))
        self._settings.setValue("vision/output", cfg["output"])
        self._settings.setValue("vision/link_context", bool(cfg["link_context"]))
        self._settings.setValue("vision/calib_yaml", cfg["calib_yaml"])
        self._settings.setValue("vision/view_mode", self.vision_panel.view_mode())
        self._settings.sync()

    def _save_setting(self, key: str, value) -> None:
        self._settings.setValue(key, value)
        self._settings.sync()

    def _save_pen_drive_settings(self, *, sync: bool = True) -> None:
        self._settings.setValue("pen_drive/profile_version", PEN_DRIVE_PROFILE_VERSION)
        for widget_name, ini_key, _field in PEN_DRIVE_INI_MAP:
            widget = self._find_child(widget_name)
            if widget is None:
                continue
            if isinstance(widget, QComboBox):
                val = widget.currentData()
                if val is None:
                    val = int(widget.currentText() or PEN_DRIVE_DEFAULTS["subdivision"])
                self._settings.setValue(ini_key, int(val))
            else:
                self._settings.setValue(ini_key, int(widget.value()))
        if sync:
            self._settings.sync()

    def get_pen_drive_config(self) -> dict:
        subdiv_combo = self._find_child("penSubdivCombo")
        subdiv = PEN_DRIVE_DEFAULTS["subdivision"]
        if subdiv_combo is not None:
            data = subdiv_combo.currentData()
            subdiv = int(data) if data is not None else int(subdiv_combo.currentText() or subdiv)
        return {
            "current_ma": int(self._find_child("penCurrentSpin").value()),
            "subdivision": subdiv,
            "start_speed": int(self._find_child("penStartSpeedSpin").value()),
            "acc_time": int(self._find_child("penAccTimeSpin").value()),
            "dec_time": int(self._find_child("penDecTimeSpin").value()),
            "reverse_settle_s": int(self._find_child("penSettleMsSpin").value()) / 1000.0,
        }

    def _on_pen_drive_toggled(self, expanded: bool) -> None:
        state = bool(expanded)
        btn = self._find_child("penDriveToggleBtn")
        if btn is not None:
            btn.setText("驱动调优 ▲" if state else "驱动调优 ▼")
        drawer = self._find_child("penDriveDrawer")
        if drawer is not None:
            drawer.setVisible(state)
        self._schedule_layout_save()

    def _on_pen_drive_param_changed(self) -> None:
        self._save_pen_drive_settings(sync=True)
        self._update_pen_drive_hint()
        self.pen_drive_config_changed.emit(self.get_pen_drive_config())

    def reset_pen_drive_defaults(self) -> None:
        for widget_name, _ini_key, field in PEN_DRIVE_INI_MAP:
            widget = self._find_child(widget_name)
            if widget is None:
                continue
            prev = widget.blockSignals(True)
            try:
                default_val = PEN_DRIVE_DEFAULTS[field]
                if isinstance(widget, QComboBox):
                    idx = widget.findData(default_val)
                    if idx >= 0:
                        widget.setCurrentIndex(idx)
                else:
                    widget.setValue(int(default_val))
            finally:
                widget.blockSignals(prev)
        self._on_pen_drive_param_changed()

    def _update_pen_drive_hint(self) -> None:
        lbl = self._find_child("penDriveHintLabel")
        speed_spin = self._find_child("penSpeedSpin")
        if lbl is None or speed_spin is None:
            return
        speed = float(speed_spin.value())
        cfg = self.get_pen_drive_config()
        rpm = PenetrationMotorController.mm_s_to_rpm(speed)
        khz = speed * PenetrationMotorController.REVS_PER_MM * cfg["subdivision"] / 1000.0
        is_high = speed > PenetrationMotorController.RECOMMENDED_MAX_SPEED_MM_S or khz > 100.0
        text = f"{rpm}rpm·{khz:.1f}kHz·{cfg['current_ma']}mA"
        if is_high:
            text += " [高速]"
        lbl.setText(text)
        lbl.setProperty("highSpeed", bool(is_high))
        lbl.style().unpolish(lbl)
        lbl.style().polish(lbl)
        lbl.setToolTip(
            f"贯入速度 {speed:.2f} mm/s = {rpm} rpm ({khz:.1f} kHz) | "
            f"电流 {cfg['current_ma']} mA · 细分 {cfg['subdivision']} · "
            f"起速 {cfg['start_speed']} · 加速 {cfg['acc_time']} · "
            f"减速 {cfg['dec_time']} · 停稳 {int(round(cfg['reverse_settle_s'] * 1000))} ms"
        )

    def set_control_mode(self, mode: str) -> None:
        if mode not in ("all", "chassis", "pen"):
            mode = "all"
        self._control_mode = mode
        self._activate_func_tab(0)
        chassis_grp = self._find_child("chassisGroup")
        pen_grp = self._find_child("penGroup")
        cut_grp = self._find_child("cutGroup")
        chassis_grp.setVisible(mode in ("all", "chassis"))
        pen_grp.setVisible(mode in ("all", "pen"))
        cut_grp.setVisible(mode in ("all", "pen"))
        for btn, name in zip(self._mode_buttons, ("all", "chassis", "pen")):
            btn.setChecked(name == mode)
        self._schedule_layout_save()

    def _on_toggle_sdo_table(self, collapsed: bool) -> None:
        self._find_child("bottomStackedWidget").setVisible(not collapsed)
        bottom_frame = self._find_child("bottomPanelFrame")
        if bottom_frame is not None:
            bottom_frame.setMaximumHeight(36 if collapsed else 16777215)
        self._find_child("toggleSdoTableBtn").setText("展开底盘区" if collapsed else "收起底盘区")
        self._schedule_layout_save()

    def _activate_bottom_tab(self, index: int) -> None:
        self._find_child("bottomStackedWidget").setCurrentIndex(index)
        toggle = self._find_child("toggleSdoTableBtn")
        if toggle is not None and toggle.isChecked():
            toggle.setChecked(False)
        self._schedule_layout_save()

    def _on_bottom_page_changed(self, index: int) -> None:
        for idx, btn in enumerate(self._bottom_tab_buttons):
            if btn is not None:
                btn.setChecked(idx == index)
        self._schedule_layout_save()

    def _trigger_vision_save(self) -> None:
        if self.vision_panel.save_btn.isEnabled():
            self.vision_save_requested.emit()

    def set_vision_running(self, running: bool, fresh: bool = False) -> None:
        state = bool(running)
        self._vision_running = state
        btn = self._find_child("visionQuickStartBtn")
        if btn is not None:
            btn.setText("停止" if state else "识别")
            btn.setProperty("running", state)
            btn.style().unpolish(btn)
            btn.style().polish(btn)
        light = self._find_child("visionStatusLight")
        if light is not None:
            light.setStyleSheet(LIGHT_ON if state else LIGHT_OFF)
        lbl = self._find_child("visionStatusLabel")
        if lbl is not None:
            lbl.setText("识别中" if state else "待机")
            lbl.setStyleSheet("color:#00c853;" if state else "color:#ff5252;")
        self.vision_panel.set_running(state, fresh=fresh)

    def register_extension_tab(
        self,
        title: str,
        control_widget: QWidget,
        plot_title: str | None = None,
        plot_widget: QWidget | None = None,
    ) -> int:
        """为后续新增功能模块动态注册控制页签与可选右侧视图页。"""
        func_stack = self._find_child("funcStackedWidget")
        func_bar_layout = self._find_child("funcTabBar").layout()
        func_index = func_stack.addWidget(control_widget)

        tab_btn = QPushButton(title)
        tab_btn.setCheckable(True)
        tab_btn.setProperty("tabBtn", True)
        tab_btn.clicked.connect(lambda _checked=False, idx=func_index: self._activate_func_tab(idx))
        spacer = self._find_child("funcTabSpacer")
        insert_pos = -1
        if spacer is not None:
            for idx in range(func_bar_layout.count()):
                if func_bar_layout.itemAt(idx).spacerItem() is not None:
                    insert_pos = idx
                    break
        if insert_pos < 0:
            insert_pos = max(0, func_bar_layout.count() - 1)
        func_bar_layout.insertWidget(insert_pos, tab_btn)
        self._func_tab_buttons.append(tab_btn)

        if plot_widget is not None:
            plot_stack = self._find_child("plotStackedWidget")
            plot_bar_layout = self._find_child("plotTabBar").layout()
            plot_index = plot_stack.addWidget(plot_widget)
            plot_btn = QPushButton(plot_title or title)
            plot_btn.setCheckable(True)
            plot_btn.setProperty("tabBtn", True)
            plot_btn.clicked.connect(
                lambda _checked=False, idx=plot_index: self._activate_plot_tab(idx)
            )
            plot_insert = len(self._builtin_plot_buttons) + len(self._plot_tab_buttons)
            plot_bar_layout.insertWidget(plot_insert, plot_btn)
            self._plot_tab_buttons.append(plot_btn)
        return func_index

    def _activate_func_tab(self, index: int) -> None:
        stack = self._find_child("funcStackedWidget")
        stack.setCurrentIndex(index)
        if index > 0:
            for btn in self._mode_buttons:
                btn.setChecked(False)
            for idx in range(3, len(self._func_tab_buttons)):
                self._func_tab_buttons[idx].setChecked((idx - 2) == index)
        else:
            for idx in range(3, len(self._func_tab_buttons)):
                self._func_tab_buttons[idx].setChecked(False)

    def set_plot_view_mode(self, mode: str) -> None:
        if mode not in ("all", "coop", "sensor"):
            mode = "all"
        self._plot_view_mode = mode
        self._find_child("plotStackedWidget").setCurrentIndex(0)
        pen_grp = self._find_child("penPlotGroup")
        cut_grp = self._find_child("cutPlotGroup")
        sensor_grp = self._find_child("sensorPlotGroup")
        if pen_grp is not None:
            pen_grp.setVisible(mode in ("all", "coop"))
        if cut_grp is not None:
            cut_grp.setVisible(mode in ("all", "coop"))
        if sensor_grp is not None:
            sensor_grp.setVisible(mode in ("all", "sensor"))

        curve_splitter = self._find_child("curvePairSplitter")
        if curve_splitter is not None:
            if mode == "coop":
                curve_splitter.setSizes([400, 400, 0])
            elif mode == "sensor":
                curve_splitter.setSizes([0, 0, 800])
            else:
                curve_splitter.setSizes([240, 240, 310])

        for btn, name in zip(self._builtin_plot_buttons, ("coop", "sensor", "all")):
            if btn is not None:
                btn.setChecked(name == mode)
        for btn in self._plot_tab_buttons:
            if btn is not None:
                btn.setChecked(False)

        if mode in ("all", "coop"):
            self._pen_plot_dirty = True
            self._cut_plot_dirty = True
        if mode in ("all", "sensor"):
            self._sensor_plot_dirty = True
        QTimer.singleShot(0, self._flush_dirty_plots)
        self._schedule_layout_save()

    def _activate_plot_tab(self, index: int) -> None:
        self._find_child("plotStackedWidget").setCurrentIndex(index)

    def _on_plot_page_changed(self, index: int) -> None:
        if index == 0:
            for btn, name in zip(self._builtin_plot_buttons, ("coop", "sensor", "all")):
                if btn is not None:
                    btn.setChecked(name == self._plot_view_mode)
            for btn in self._plot_tab_buttons:
                if btn is not None:
                    btn.setChecked(False)
            if self._plot_view_mode in ("all", "coop"):
                self._pen_plot_dirty = True
                self._cut_plot_dirty = True
            if self._plot_view_mode in ("all", "sensor"):
                self._sensor_plot_dirty = True
            QTimer.singleShot(0, self._flush_dirty_plots)
        else:
            for btn in self._builtin_plot_buttons:
                if btn is not None:
                    btn.setChecked(False)
            for idx, btn in enumerate(self._plot_tab_buttons, start=1):
                if btn is not None:
                    btn.setChecked(idx == index)

    def get_chassis_speed_mm_s(self) -> float:
        return float(self._find_child("chassisSpeedSpin").value())

    def get_chassis_distance_mm(self) -> float:
        return float(self._find_child("chassisDistSpin").value())

    def set_chassis_distance_mm(self, dist_mm: float) -> None:
        spin = self._find_child("chassisDistSpin")
        if spin is not None:
            clamped = max(spin.minimum(), min(spin.maximum(), abs(float(dist_mm))))
            spin.setValue(round(clamped, 1))

    def _sync_steering_limits(self) -> None:
        self.steering_wheel.set_limits(
            self.get_chassis_speed_mm_s() / 1000.0,
            DEFAULT_STEERING_MAX_WZ_RAD_S,
        )

    def chassis_drive_mode(self) -> str:
        return self._chassis_drive_mode

    def set_chassis_drive_mode(
        self,
        mode: str,
        *,
        persist: bool = True,
        emit_signal: bool = True,
    ) -> None:
        normalized = (
            CHASSIS_DRIVE_MODE_HOLD
            if str(mode).strip().lower() == CHASSIS_DRIVE_MODE_HOLD
            else CHASSIS_DRIVE_MODE_CLICK
        )
        prev = self._chassis_drive_mode
        self._chassis_drive_mode = normalized
        self._held_chassis_linear_btn = None
        click_btn = self._find_child("chassisDriveClickBtn")
        hold_btn = self._find_child("chassisDriveHoldBtn")
        if click_btn is not None:
            click_btn.blockSignals(True)
            click_btn.setChecked(normalized == CHASSIS_DRIVE_MODE_CLICK)
            click_btn.blockSignals(False)
        if hold_btn is not None:
            hold_btn.blockSignals(True)
            hold_btn.setChecked(normalized == CHASSIS_DRIVE_MODE_HOLD)
            hold_btn.blockSignals(False)
        fwd_btn = self._find_child("chassisFwdBtn")
        bwd_btn = self._find_child("chassisBwdBtn")
        if normalized == CHASSIS_DRIVE_MODE_HOLD:
            if fwd_btn is not None:
                fwd_btn.setToolTip("长按持续纯直线前进 (Wz=0)，松开或窗口失焦立即停止")
            if bwd_btn is not None:
                bwd_btn.setToolTip("长按持续纯直线后退 (Wz=0)，松开或窗口失焦立即停止")
        else:
            if fwd_btn is not None:
                fwd_btn.setToolTip("单击持续纯直线前进 (Wz=0)，点击「■ 停止」或按 Space 停机")
            if bwd_btn is not None:
                bwd_btn.setToolTip("单击持续纯直线后退 (Wz=0)，点击「■ 停止」或按 Space 停机")
        if persist:
            self._settings.setValue("chassis/drive_mode", normalized)
            self._settings.sync()
        if emit_signal and prev != normalized:
            self.chassis_drive_mode_changed.emit(normalized)

    def _set_btn_active(self, btn: QPushButton | None, active: bool) -> None:
        if btn is None:
            return
        if bool(btn.property("active")) != bool(active):
            btn.setProperty("active", bool(active))
            btn.style().unpolish(btn)
            btn.style().polish(btn)

    def _set_continuous_btn_highlight(self, direction: int) -> None:
        for btn, target_dir in (
            (self._find_child("chassisFwdBtn"), 1),
            (self._find_child("chassisBwdBtn"), -1),
        ):
            self._set_btn_active(btn, direction == target_dir)

    def clear_chassis_linear_hold(self) -> None:
        self._held_chassis_linear_btn = None

    def clear_sustain_hold_state(self, target: str = "all") -> None:
        targets = ("pen", "cut") if target == "all" else (target,)
        for key in targets:
            btn = self._held_sustain_btns.get(key)
            if btn is not None:
                self._set_btn_active(btn, False)
                self._held_sustain_btns[key] = None
        if target in ("all", "pen"):
            for name in ("penUpSustainBtn", "penDownSustainBtn"):
                self._set_btn_active(self._find_child(name), False)
        if target in ("all", "cut"):
            for name in ("cutCwSustainBtn", "cutCcwSustainBtn"):
                self._set_btn_active(self._find_child(name), False)

    def _on_chassis_linear_clicked(self, direction: int) -> None:
        if self._chassis_drive_mode != CHASSIS_DRIVE_MODE_CLICK:
            return
        self.chassis_continuous_drive_requested.emit(
            int(direction), float(self.get_chassis_speed_mm_s())
        )

    def _on_chassis_linear_pressed(self, btn: QPushButton, direction: int) -> None:
        if self._chassis_drive_mode != CHASSIS_DRIVE_MODE_HOLD:
            return
        self._held_chassis_linear_btn = btn
        self.chassis_hold_drive_requested.emit(
            int(direction), float(self.get_chassis_speed_mm_s())
        )

    def _on_chassis_linear_released(self) -> None:
        if self._held_chassis_linear_btn is not None:
            self._release_chassis_linear("松开底盘按钮，已请求停止")

    def _release_chassis_linear(self, reason: str) -> None:
        had = self._held_chassis_linear_btn is not None
        self._held_chassis_linear_btn = None
        if had:
            self._request_chassis_stop(reason)

    def _on_sustain_pressed(self, target: str, btn: QPushButton, signal) -> None:
        self.clear_sustain_hold_state(target)
        self._held_sustain_btns[target] = btn
        self._set_btn_active(btn, True)
        spin_name = "penSpeedSpin" if target == "pen" else "cutSpeedSpin"
        signal.emit(float(self._find_child(spin_name).value()))

    def _release_sustain(self, target: str) -> None:
        had = self._held_sustain_btns.get(target) is not None
        self.clear_sustain_hold_state(target)
        if had:
            stop_sig = self.pen_stop_requested if target == "pen" else self.cut_stop_requested
            stop_sig.emit()

    def _on_pen_stop_clicked(self) -> None:
        self.clear_sustain_hold_state("pen")
        self.pen_stop_requested.emit()

    def _on_cut_stop_clicked(self) -> None:
        self.clear_sustain_hold_state("cut")
        self.cut_stop_requested.emit()

    def set_active_chassis_button(self, button: QPushButton | None) -> None:
        self.active_chassis_button = button

    def _request_chassis_stop(self, reason: str) -> None:
        self.active_chassis_button = None
        self._held_chassis_linear_btn = None
        self.steering_wheel.reset_center(emit_release=False)
        self.chassis_stop_requested.emit(reason)

    def _is_button_still_held(self, btn: QPushButton) -> bool:
        return bool(
            self.isActiveWindow()
            and ((QApplication.mouseButtons() & Qt.MouseButton.LeftButton) or btn.isDown())
        )

    def _refresh_chassis_hold(self) -> None:
        if self.steering_wheel.is_dragging:
            if self.isActiveWindow() and QApplication.mouseButtons() & Qt.MouseButton.LeftButton:
                self.chassis_heartbeat_requested.emit()
            else:
                self.steering_wheel.reset_center(
                    emit_release=True, reason="方向盘失焦或按压结束，已请求停止"
                )
        if self._held_chassis_linear_btn is not None:
            if self._is_button_still_held(self._held_chassis_linear_btn):
                self.chassis_heartbeat_requested.emit()
            else:
                self._release_chassis_linear("底盘按键失焦或按压结束，已请求停止")
        for target in ("pen", "cut"):
            sbtn = self._held_sustain_btns.get(target)
            if sbtn is not None and not self._is_button_still_held(sbtn):
                self._release_sustain(target)

    def eventFilter(self, watched, event):
        kind = event.type()
        if kind in (QEvent.Type.ApplicationDeactivate, QEvent.Type.WindowDeactivate):
            if self.steering_wheel.is_dragging:
                self.steering_wheel.reset_center(emit_release=True, reason="窗口失焦，方向盘已回中停止")
            if self._held_chassis_linear_btn is not None:
                self._release_chassis_linear("窗口失焦，底盘已请求停止")
            for target in ("pen", "cut"):
                if self._held_sustain_btns.get(target) is not None:
                    self._release_sustain(target)
        elif kind == QEvent.Type.MouseButtonRelease:
            if not hasattr(event, "button") or event.button() == Qt.MouseButton.LeftButton:
                if self.steering_wheel.is_dragging:
                    self.steering_wheel.reset_center(emit_release=True, reason="方向盘已松开，已请求停止")
                if self._held_chassis_linear_btn is not None:
                    self._release_chassis_linear("松开底盘按钮，已请求停止")
                for target in ("pen", "cut"):
                    if self._held_sustain_btns.get(target) is not None:
                        self._release_sustain(target)
        elif kind == QEvent.Type.KeyPress and event.key() in (Qt.Key.Key_Space, Qt.Key.Key_Escape):
            if event.key() == Qt.Key.Key_Escape and self.isFullScreen():
                self.showMaximized()
            self._trigger_global_emergency_stop()
            return True
        return super().eventFilter(watched, event)

    def _trigger_global_emergency_stop(self) -> None:
        self.active_chassis_button = None
        self._held_chassis_linear_btn = None
        self.clear_sustain_hold_state("all")
        self.steering_wheel.reset_center(emit_release=False)
        self.global_emergency_stop_requested.emit()

    def _on_chassis_connect_clicked(self) -> None:
        if self._chassis_connected:
            self.chassis_disconnect_requested.emit()
            return
        port = self.selected_chassis_port()
        if not port:
            self.statusBar().showMessage("请先选择有效的底盘串口", 3000)
            return
        btn = self._find_child("chassisConnectBtn")
        btn.setText("连接中")
        btn.setEnabled(False)
        self.chassis_connect_requested.emit(port)

    def _on_pen_motor_connect_clicked(self) -> None:
        if self._pen_motor_connected:
            self.pen_motor_disconnect_requested.emit()
            return
        port = self.selected_pen_port()
        if not port:
            self.statusBar().showMessage("请先选择有效的机构串口", 3000)
            return
        btn = self._find_child("penMotorConnectBtn")
        btn.setText("连接中")
        btn.setEnabled(False)
        self.pen_motor_connect_requested.emit(port)

    def _on_sensor_connect_clicked(self) -> None:
        if self._sensor_connected:
            self.sensor_disconnect_requested.emit()
            return
        if self.selected_sensor_mode() == SENSOR_MODE_RS485 and not self.selected_sensor_port():
            self.statusBar().showMessage("请先选择有效的传感器 RS485 串口", 3000)
            return
        btn = self._find_child("sensorConnectBtn")
        btn.setText("连接中")
        btn.setEnabled(False)
        self.sensor_connect_requested.emit()

    def _on_imu_connect_clicked(self) -> None:
        if self._imu_connected:
            self.imu_disconnect_requested.emit()
            return
        btn = self._find_child("imuConnectBtn")
        btn.setText("连接中")
        btn.setEnabled(False)
        self.imu_connect_requested.emit()

    def _on_connect_all_clicked(self) -> None:
        if self._chassis_connected and self._pen_motor_connected and self._sensor_connected:
            self.disconnect_all_requested.emit()
        else:
            self.connect_all_requested.emit()

    def _on_overload_toggled(self, enabled: bool) -> None:
        self._find_child("overloadProtectBtn").setText("超限:开" if enabled else "超限:关")
        self.overload_protection_toggled.emit(bool(enabled))

    def _on_park_interlock_toggled(self, enabled: bool) -> None:
        self._find_child("parkInterlockBtn").setText("驻车:开" if enabled else "驻车:关")
        self.park_interlock_toggled.emit(bool(enabled))

    def _emit_limits_changed(self) -> None:
        force_lim, torque_lim = self.get_limits()
        self.overload_limits_changed.emit(force_lim, torque_lim)

    def _on_pen_acq_toggled(self, checked: bool) -> None:
        self._find_child("penAcqBtn").setText("停止采集" if checked else "开始采集")
        self.pen_acq_toggled.emit(bool(checked))

    def _on_cut_acq_toggled(self, checked: bool) -> None:
        self._find_child("cutAcqBtn").setText("停止采集" if checked else "开始采集")
        self.cut_acq_toggled.emit(bool(checked))

    def set_pen_acq_checked(self, checked: bool) -> None:
        btn = self._find_child("penAcqBtn")
        if btn.isChecked() != bool(checked):
            btn.setChecked(bool(checked))

    def set_cut_acq_checked(self, checked: bool) -> None:
        btn = self._find_child("cutAcqBtn")
        if btn.isChecked() != bool(checked):
            btn.setChecked(bool(checked))

    def _browse_save_dir(self, prefix: str) -> None:
        path_edit = self._find_child(f"{prefix}SavePath")
        current = path_edit.text().strip() or os.path.expanduser("~")
        selected = QFileDialog.getExistingDirectory(self, "选择数据保存文件夹", current)
        if selected:
            path_edit.setText(selected)

    def _emit_save_request(self, prefix: str) -> None:
        save_dir = self._find_child(f"{prefix}SavePath").text().strip()
        if not save_dir or not os.path.isdir(save_dir):
            self.statusBar().showMessage("请先选择有效的保存目录", 3500)
            return
        name = self._find_child(f"{prefix}FileName").text().strip() or "01"
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        file_prefix = "penetration_motor" if prefix == "pen" else "cut_motor"
        filepath = os.path.join(save_dir, f"{file_prefix}_{stamp}_{name}.xlsx")
        if prefix == "pen":
            self.pen_save_requested.emit(filepath)
        else:
            self.cut_save_requested.emit(filepath)

    def set_serial_ports(
        self,
        entries: list[tuple[str, str]],
        preferred_chassis: str | None = None,
        preferred_pen: str | None = None,
        preferred_sensor: str | None = None,
    ) -> None:
        """entries 为 ``[(device, display_text), ...]``。"""
        for combo_name, preferred in (
            ("chassisPortCombo", preferred_chassis),
            ("penPortCombo", preferred_pen),
            ("sensorPortCombo", preferred_sensor),
        ):
            combo = self._find_child(combo_name)
            if combo is None:
                continue
            prev_data = combo.currentData()
            combo.clear()
            for dev, label in entries:
                combo.addItem(label, dev)
            target = preferred if (preferred and any(dev == preferred for dev, _ in entries)) else prev_data
            if target:
                idx = combo.findData(target)
                if idx >= 0:
                    combo.setCurrentIndex(idx)
            if not entries:
                combo.addItem("未发现串口", None)

    def set_sensor_mode(self, mode: str, persist: bool = True) -> None:
        normalized = (
            SENSOR_MODE_DAQ
            if str(mode or "").strip().lower() == SENSOR_MODE_DAQ
            else SENSOR_MODE_RS485
        )
        changed = normalized != self._sensor_mode
        self._sensor_mode = normalized
        rs_btn = self._find_child("sensorModeRs485Btn")
        daq_btn = self._find_child("sensorModeDaqBtn")
        if rs_btn is not None:
            rs_btn.setChecked(normalized == SENSOR_MODE_RS485)
        if daq_btn is not None:
            daq_btn.setChecked(normalized == SENSOR_MODE_DAQ)
        combo = self._find_child("sensorPortCombo")
        daq_lbl = self._find_child("sensorDeviceName")
        if combo is not None:
            combo.setVisible(normalized == SENSOR_MODE_RS485)
        if daq_lbl is not None:
            daq_lbl.setVisible(normalized == SENSOR_MODE_DAQ)
        if persist:
            self._save_setting("sensor/mode", normalized)
        if changed:
            self.sensor_mode_changed.emit(normalized)

    def selected_sensor_mode(self) -> str:
        return self._sensor_mode

    def get_saved_ports(self) -> tuple[str, str, str, str]:
        return (
            str(self._settings.value("ports/last_chassis_port", "") or ""),
            str(self._settings.value("ports/last_chassis_hwid", "") or ""),
            str(self._settings.value("ports/last_pen_port", "") or ""),
            str(self._settings.value("ports/last_pen_hwid", "") or ""),
        )

    def get_saved_sensor_port(self) -> tuple[str, str]:
        return (
            str(self._settings.value("ports/last_sensor_port", "") or ""),
            str(self._settings.value("ports/last_sensor_hwid", "") or ""),
        )

    def save_chassis_port(self, port: str, hwid: str = "") -> None:
        self._save_setting("ports/last_chassis_port", str(port or ""))
        self._save_setting("ports/last_chassis_hwid", str(hwid or ""))

    def save_pen_port(self, port: str, hwid: str = "") -> None:
        self._save_setting("ports/last_pen_port", str(port or ""))
        self._save_setting("ports/last_pen_hwid", str(hwid or ""))

    def save_sensor_port(self, port: str, hwid: str = "") -> None:
        self._save_setting("ports/last_sensor_port", str(port or ""))
        self._save_setting("ports/last_sensor_hwid", str(hwid or ""))

    def selected_chassis_port(self) -> str:
        data = self._find_child("chassisPortCombo").currentData()
        return str(data) if data else ""

    def selected_pen_port(self) -> str:
        data = self._find_child("penPortCombo").currentData()
        return str(data) if data else ""

    def selected_sensor_port(self) -> str:
        combo = self._find_child("sensorPortCombo")
        data = combo.currentData() if combo is not None else None
        return str(data) if data else ""

    def set_chassis_connected(self, connected: bool) -> None:
        state = bool(connected)
        self._chassis_connected = state
        btn = self._find_child("chassisConnectBtn")
        btn.setText("断开" if state else "连接")
        btn.setProperty("connected", state)
        btn.setEnabled(True)
        btn.style().unpolish(btn)
        btn.style().polish(btn)
        self._find_child("chassisStatusLight").setStyleSheet(LIGHT_ON if state else LIGHT_OFF)
        lbl = self._find_child("chassisStatusLabel")
        lbl.setText("已连接" if state else "未连接")
        lbl.setStyleSheet("color:#00c853;" if state else "color:#ff5252;")
        for b in self.chassis_buttons:
            b.setEnabled(state)
        for b in self.chassis_distance_buttons:
            if b is not None:
                b.setEnabled(state)
        zero_odom_btn = self._find_child("chassisZeroOdomBtn")
        if zero_odom_btn is not None:
            zero_odom_btn.setEnabled(state)
        self._find_child("chassisStopBtn").setEnabled(state)
        self.steering_wheel.setEnabled(state)
        if not state:
            self._held_chassis_linear_btn = None
        self._find_child("chassisPortCombo").setEnabled(not state)
        self.vision_panel.set_chassis_ready_for_target(state)
        self._refresh_connect_all_btn()

    def set_pen_motor_connected(self, connected: bool) -> None:
        state = bool(connected)
        self._pen_motor_connected = state
        if not state:
            self.clear_sustain_hold_state("all")
        btn = self._find_child("penMotorConnectBtn")
        btn.setText("断开" if state else "连接")
        btn.setProperty("connected", state)
        btn.setEnabled(True)
        btn.style().unpolish(btn)
        btn.style().polish(btn)
        self._find_child("penMotorStatusLight").setStyleSheet(LIGHT_ON if state else LIGHT_OFF)
        lbl = self._find_child("penMotorStatusLabel")
        lbl.setText("已连接" if state else "未连接")
        lbl.setStyleSheet("color:#00c853;" if state else "color:#ff5252;")
        self._find_child("penPortCombo").setEnabled(not state)
        self._refresh_connect_all_btn()

    def set_sensor_connected(self, connected: bool) -> None:
        state = bool(connected)
        self._sensor_connected = state
        btn = self._find_child("sensorConnectBtn")
        btn.setText("断开" if state else "连接")
        btn.setProperty("connected", state)
        btn.setEnabled(True)
        btn.style().unpolish(btn)
        btn.style().polish(btn)
        self._find_child("sensorStatusLight").setStyleSheet(LIGHT_ON if state else LIGHT_OFF)
        lbl = self._find_child("sensorStatusLabel")
        lbl.setText("已连接" if state else "未连接")
        lbl.setStyleSheet("color:#00c853;" if state else "color:#ff5252;")
        for widget_name in ("sensorModeRs485Btn", "sensorModeDaqBtn", "sensorPortCombo"):
            widget = self._find_child(widget_name)
            if widget is not None:
                widget.setEnabled(not state)
        self._refresh_connect_all_btn()

    def set_imu_connected(self, connected: bool) -> None:
        state = bool(connected)
        self._imu_connected = state
        btn = self._find_child("imuConnectBtn")
        if btn is not None:
            btn.setText("断IMU" if state else "连IMU")
            btn.setProperty("connected", state)
            btn.setEnabled(True)
            btn.style().unpolish(btn)
            btn.style().polish(btn)
        light = self._find_child("imuStatusLight")
        if light is not None:
            light.setStyleSheet(LIGHT_ON if state else LIGHT_OFF)

    def _refresh_connect_all_btn(self) -> None:
        both = self._chassis_connected and self._pen_motor_connected and self._sensor_connected
        btn = self._find_child("connectAllBtn")
        btn.setText("全断" if both else "全连")
        btn.setProperty("connected", both)
        btn.style().unpolish(btn)
        btn.style().polish(btn)

    def get_limits(self) -> tuple[float, float]:
        return (
            float(self._find_child("penForceLimitSpin").value()),
            float(self._find_child("cutTorqueLimitSpin").value()),
        )

    def is_overload_protection_enabled(self) -> bool:
        return bool(self._find_child("overloadProtectBtn").isChecked())

    def is_park_interlock_enabled(self) -> bool:
        return bool(self._find_child("parkInterlockBtn").isChecked())

    def update_chassis_state(self, state: dict) -> None:
        vx, wz = state.get("target", (0.0, 0.0))
        self.steering_wheel.show_command_pose(vx, wz)
        dist_move = state.get("distance_move") or {}
        cont_drive = state.get("continuous_drive") or {}
        cont_dir = int(cont_drive.get("direction", 0)) if cont_drive.get("active") else 0
        self._set_continuous_btn_highlight(cont_dir)
        reason = state.get("reason", "")
        if dist_move.get("active"):
            target_mm = float(dist_move.get("target_mm", 0.0))
            traveled_mm = float(dist_move.get("traveled_mm", 0.0))
            rem_mm = float(dist_move.get("remaining_mm", 0.0))
            reason = (
                f"定距执行({dist_move.get('source', '直线')})："
                f"已走 {traveled_mm:+.1f}/{target_mm:+.1f} mm · 剩 {rem_mm:+.1f} mm · Vx={vx * 1000.0:+.1f} mm/s"
            )
        elif cont_drive.get("active"):
            dir_txt = "前进" if cont_dir > 0 else "后退"
            if cont_drive.get("mode") == CHASSIS_DRIVE_MODE_HOLD:
                reason = f"长按{dir_txt}中：Vx={vx * 1000.0:+.1f} mm/s (Wz=0) · 松开按键即停"
            else:
                reason = (
                    f"持续{dir_txt}中：Vx={vx * 1000.0:+.1f} mm/s (Wz=0) · "
                    "点击「■ 停止」或按 Space 停机"
                )
        elif state.get("moving"):
            reason += f"  Vx={vx * 1000.0:+.1f} mm/s  Wz={wz:+.3f} rad/s  剩余 {state.get('remaining', 0.0):.1f}s"
        self._find_child("chassisMotionStatus").setText(reason)
        self._find_child("chassisCounterCompact").setText(
            f"TX {state.get('tx_frames', 0)} / RX {state.get('rx_bytes', 0)}B / SDO {state.get('sdo_frames', 0)}"
        )
        self._find_child("chassisTxHexLabel").setText("TX  " + (state.get("last_tx") or "—"))

        odom = state.get("odom")
        odom_lbl = self._find_child("chassisOdomLabel")
        pbar = self._find_child("chassisMoveProgressBar")
        if odom_lbl is not None:
            if isinstance(odom, dict):
                x_mm = float(odom.get("x_mm", 0.0))
                if odom.get("valid"):
                    odom_src = str(odom.get("odom_source") or "")
                    stale_w = "".join(str(w) for w in (odom.get("stale_wheels") or ()))
                    if odom_src == "sdo_velocity":
                        src_tag = "SDO"
                    elif odom_src == "sdo_velocity_partial":
                        src_tag = f"SDO缺{stale_w}" if stale_w else "SDO降级"
                    else:
                        src_tag = "24B"
                    odom_lbl.setText(f"里程 X: {x_mm:+.1f} mm · {src_tag}")
                else:
                    odom_lbl.setText(f"里程 X: {x_mm:+.1f} mm · 等待反馈")
            elif self._chassis_connected:
                odom_lbl.setText("里程 X: +0.0 mm · 等待反馈")
        if pbar is not None and dist_move:
            pct = int(max(0, min(100, round(float(dist_move.get("progress_pct", 0.0))))))
            pbar.setValue(pct)
            if dist_move.get("active"):
                pbar.setFormat(
                    f"{float(dist_move.get('traveled_mm', 0.0)):+.0f}/{float(dist_move.get('target_mm', 0.0)):+.0f}mm ({pct}%)"
                )
            elif dist_move.get("status") == "completed":
                pbar.setFormat(f"到位 {pct}%")
            elif dist_move.get("status") in ("stopped", "error"):
                pbar.setFormat("已中止")
            else:
                pbar.setFormat("%p%")

        telemetry = state.get("telemetry")
        vel_info = state.get("chassis_velocity")
        if vel_info is None and (telemetry is not None or state.get("motor_monitoring")):
            vel_info = resolve_chassis_velocity(telemetry, state.get("motor_monitoring"))

        if vel_info is not None:
            vx_val = float(vel_info["vx_m_s"])
            wz_val = float(vel_info["wz_rad_s"])
            src_kind = str(vel_info.get("source") or "")
            stale_w = [str(w) for w in (vel_info.get("stale_wheels") or ()) if str(w)]
            miss_txt = "".join(stale_w)
            is_sdo = src_kind in ("sdo_velocity", "sdo_velocity_partial")
            vx_txt = f"{vx_val:+.4f}" if is_sdo else f"{vx_val:+.3f}"
            wz_txt = f"{wz_val:+.4f}" if is_sdo else f"{wz_val:+.3f}"
            if src_kind == "sdo_velocity":
                src_hint = "SDO 0.1rpm 四轮合成 (D=0.15 m)"
                sdo_suffix = (
                    f" ｜ SDO 0.1rpm 合成：Vx={vx_val:+.4f} m/s ({vx_val * 1000.0:+.2f} mm/s), "
                    f"Wz={wz_val:+.4f} rad/s (D=0.15m)"
                )
            elif src_kind == "sdo_velocity_partial":
                src_hint = f"SDO 0.1rpm 余轮降级(缺{miss_txt}轮, D=0.15 m)"
                sdo_suffix = (
                    f" ｜ SDO 余轮降级(缺{miss_txt}轮)：Vx={vx_val:+.4f} m/s ({vx_val * 1000.0:+.2f} mm/s), "
                    f"Wz={wz_val:+.4f} rad/s (D=0.15m)"
                )
            else:
                src_hint = "24B 标准帧整型截断 (1 mm/s)"
                sdo_suffix = f" ｜ 缺{miss_txt}轮" if stale_w else ""
            vx_lbl = self._find_child("vxVal")
            wz_lbl = self._find_child("wzVal")
            vx_lbl.setText(vx_txt)
            wz_lbl.setText(wz_txt)
            vx_lbl.setToolTip(f"{vx_val * 1000.0:+.2f} mm/s · 数据源: {src_hint}")
            wz_lbl.setToolTip(f"{wz_val:+.4f} rad/s · 数据源: {src_hint}")
            if telemetry:
                self._find_child("chassisVoltVal").setText(f"{telemetry['voltage_v']:.2f}V")
                self._find_child("chassisFrameDetail").setText(
                    f"底盘 24B 反馈：Vx={telemetry['vx_m_s']:+.3f} m/s, Vy={telemetry['vy_m_s']:+.3f} m/s, "
                    f"Wz={telemetry['wz_rad_s']:+.3f} rad/s, 电压={telemetry['voltage_v']:.3f} V, "
                    f"Flag_Stop={telemetry['flag_stop']}, Accel={telemetry['accel_raw']}, Gyro={telemetry['gyro_raw']}"
                    + sdo_suffix
                )
            else:
                self._find_child("chassisVoltVal").setText("-- V")
                self._find_child("chassisFrameDetail").setText(
                    f"底盘速度：{sdo_suffix.lstrip(' ｜')}"
                    if sdo_suffix
                    else "底盘帧: 尚未接收有效 24 字节底盘反馈"
                )
        elif telemetry:
            self._find_child("vxVal").setText(f"{telemetry['vx_m_s']:+.3f}")
            self._find_child("wzVal").setText(f"{telemetry['wz_rad_s']:+.3f}")
            self._find_child("chassisVoltVal").setText(f"{telemetry['voltage_v']:.2f}V")
            self._find_child("chassisFrameDetail").setText(
                f"底盘 24B 反馈：Vx={telemetry['vx_m_s']:+.3f} m/s, Vy={telemetry['vy_m_s']:+.3f} m/s, "
                f"Wz={telemetry['wz_rad_s']:+.3f} rad/s, 电压={telemetry['voltage_v']:.3f} V, "
                f"Flag_Stop={telemetry['flag_stop']}, Accel={telemetry['accel_raw']}, Gyro={telemetry['gyro_raw']}"
            )
        else:
            self.clear_chassis_readouts()

        self._sdo_frames_count = int(state.get("sdo_frames", 0))
        self.update_motor_monitoring(state.get("motor_monitoring", {}))
        self._update_sample_stats()

        sdo_age = state.get("sdo_age")
        if sdo_age is None:
            if state.get("rx_bytes", 0) == 0:
                message = "等待串口回传"
            elif state.get("valid_frames", 0) > 0:
                message = "已收到底盘反馈，但尚无电机监测；请确认下载含 SDO / 压缩回传的新固件"
            else:
                message = "已收到串口字节，但未解码到电机监测；请核对连接和回传协议"
            self.monitor_status.setText(message + "。SDO 查询由主控完成，上位机自动接收")
        elif sdo_age > 0.5:
            self.monitor_status.setText(f"SDO 回传已过期：最后收到于 {sdo_age:.1f} 秒前")
        else:
            self.monitor_status.setText(
                f"SDO 回传 {self._sdo_frames_count} 帧 · 最近 {sdo_age:.2f} 秒前；有效性按每项标志显示"
            )

    def clear_chassis_readouts(self) -> None:
        self._set_continuous_btn_highlight(0)
        vx_lbl = self._find_child("vxVal")
        wz_lbl = self._find_child("wzVal")
        vx_lbl.setText("--")
        wz_lbl.setText("--")
        vx_lbl.setToolTip("")
        wz_lbl.setToolTip("")
        self._find_child("chassisVoltVal").setText("-- V")
        odom_lbl = self._find_child("chassisOdomLabel")
        if odom_lbl is not None:
            odom_lbl.setText("里程 X: +0.0 mm · 待连接")
        pbar = self._find_child("chassisMoveProgressBar")
        if pbar is not None:
            pbar.setValue(0)
            pbar.setFormat("%p%")

    def update_motor_monitoring(self, monitoring: dict) -> None:
        names = ("POSITION", "VELOCITY", "CURRENT", "VOLTAGE", "TEMPERATURE", "STATUS", "ALARM")
        ok_color = QColor("#4ade80") if self._dark_theme else QColor("#15803d")
        warn_color = QColor("#fbbf24") if self._dark_theme else QColor("#9a5700")
        muted_color = QColor("#94a3b8") if self._dark_theme else QColor("#64748b")
        for row_index, name in enumerate("ABCD"):
            row = monitoring.get(name, {})
            node = row.get("node_id")
            node_item = QTableWidgetItem(f"{name} / {node if node is not None else '--'}")
            node_item.setTextAlignment(Qt.AlignmentFlag.AlignCenter)
            self.motor_table.setItem(row_index, 0, node_item)
            fresh_count = 0
            valid_count = 0
            unsupported_count = 0
            for column, field_name in enumerate(names, 1):
                field = row.get("fields", {}).get(field_name)
                text = "--"
                tooltip = "尚未收到该项 SDO 测量"
                if field is not None:
                    if field.get("unsupported"):
                        unsupported_count += 1
                        text = "不支持"
                        tooltip = "电机返回不支持该对象；没有使用虚构值"
                    elif field.get("valid"):
                        valid_count += 1
                        tooltip = f"原始值: {field.get('raw')}; 最近有效值: {field.get('value')}"
                        if not field.get("fresh"):
                            text = "过期"
                        else:
                            fresh_count += 1
                            value = field["value"]
                            if field_name in ("STATUS", "ALARM"):
                                text = f"0x{int(value):04X}"
                            elif field_name in ("POSITION", "TEMPERATURE"):
                                text = f"{value:g}"
                            elif field_name == "VELOCITY":
                                text = f"{value:.1f}"
                            else:
                                text = f"{value:.3f}"
                item = QTableWidgetItem(text)
                item.setTextAlignment(Qt.AlignmentFlag.AlignCenter)
                item.setToolTip(tooltip)
                self.motor_table.setItem(row_index, column, item)
            status = f"{fresh_count}/{len(names)} 项新鲜"
            st_color = ok_color
            if unsupported_count == len(names):
                status = "对象不支持"
                st_color = warn_color
            elif not valid_count and node is not None:
                status = "未就绪"
                st_color = warn_color
            elif not valid_count:
                status = "等待监测"
                st_color = muted_color
            elif not fresh_count:
                status = "过期"
                st_color = warn_color
            status_item = QTableWidgetItem(status)
            status_item.setTextAlignment(Qt.AlignmentFlag.AlignCenter)
            status_item.setForeground(st_color)
            self.motor_table.setItem(row_index, 8, status_item)

            # 同步更新“诊断与日志”页的其余 5 项动态 SDO 对象
            extra_node = QTableWidgetItem(f"{name} / {node if node is not None else '--'}")
            extra_node.setTextAlignment(Qt.AlignmentFlag.AlignCenter)
            self.sdo_extra_table.setItem(row_index, 0, extra_node)
            extra_names = ("PWM", "MODE", "TARGET_VELOCITY", "TARGET_POSITION", "INPUTS")
            for col_idx, field_name in enumerate(extra_names, 1):
                field = row.get("fields", {}).get(field_name)
                text = "--"
                if field is not None:
                    if field.get("unsupported"):
                        text = "不支持"
                    elif field.get("valid"):
                        if not field.get("fresh"):
                            text = "过期"
                        else:
                            val = field["value"]
                            if field_name == "PWM":
                                text = f"{val:.1f}%"
                            elif field_name == "INPUTS":
                                text = f"0x{int(val):04X}"
                            else:
                                text = f"{val:g}"
                extra_item = QTableWidgetItem(text)
                extra_item.setTextAlignment(Qt.AlignmentFlag.AlignCenter)
                self.sdo_extra_table.setItem(row_index, col_idx, extra_item)

    def update_pen_readouts(self, pen_mm: float | None, cut_deg: float | None) -> None:
        if pen_mm is not None:
            self._find_child("penPosVal").setText(f"{pen_mm:.3f}")
        if cut_deg is not None:
            self._find_child("cutAngleVal").setText(f"{cut_deg:.2f}")

    def clear_pen_readouts(self) -> None:
        self._find_child("penPosVal").setText("--")
        self._find_child("cutAngleVal").setText("--")

    def update_sensor_readouts(self, force_n: float, torque_nm: float) -> None:
        self._find_child("forceVal").setText(f"{force_n:.3f}")
        self._find_child("torqueVal").setText(f"{torque_nm:.4f}")

    def clear_sensor_readouts(self) -> None:
        self._find_child("forceVal").setText("--")
        self._find_child("torqueVal").setText("--")

    def update_imu_readouts(self, data: dict) -> None:
        ax, ay, az = data.get("accel", (0.0, 0.0, 0.0))
        gx, gy, gz = data.get("gyro", (0.0, 0.0, 0.0))
        pitch = float(data.get("pitch_deg", 0.0))
        roll = float(data.get("roll_deg", 0.0))
        hz = float(data.get("accel_hz") or data.get("gyro_hz") or 0.0)

        accel_lbl = self._find_child("imuAccelVal")
        gyro_lbl = self._find_child("imuGyroVal")
        att_lbl = self._find_child("imuAttitudeVal")
        if accel_lbl is not None:
            accel_lbl.setText(f"X{ax:+.2f} Y{ay:+.2f} Z{az:+.2f}")
            accel_lbl.setToolTip(
                f"D455F 加速度计 (光学坐标系 +X右/+Y下/+Z前): X={ax:+.4f}, Y={ay:+.4f}, Z={az:+.4f} m/s²"
            )
        if gyro_lbl is not None:
            gyro_lbl.setText(f"X{gx:+.3f} Y{gy:+.3f} Z{gz:+.3f}")
            gyro_lbl.setToolTip(
                f"D455F 陀螺仪 (光学坐标系 +X右/+Y下/+Z前): X={gx:+.5f}, Y={gy:+.5f}, Z={gz:+.5f} rad/s"
            )
        if att_lbl is not None:
            att_lbl.setText(f"P{pitch:+.1f}° R{roll:+.1f}° {hz:.0f}Hz")
            att_lbl.setToolTip(
                f"俯仰 Pitch={pitch:+.2f}°, 横滚 Roll={roll:+.2f}°, 实测 Accel {data.get('accel_hz', 0.0):.0f}Hz / Gyro {data.get('gyro_hz', 0.0):.0f}Hz"
            )

    def clear_imu_readouts(self) -> None:
        for name in ("imuAccelVal", "imuGyroVal", "imuAttitudeVal"):
            lbl = self._find_child(name)
            if lbl is not None:
                lbl.setText("--")
                lbl.setToolTip("")

    def append_pen_point(self, position_mm: float, force_n: float, elapsed_ms: float) -> None:
        self._pen_points.append((float(position_mm), float(force_n), float(elapsed_ms)))
        self._pen_plot_dirty = True
        self._update_sample_stats()

    def append_cut_point(self, angle_deg: float, torque_nm: float, elapsed_ms: float) -> None:
        self._cut_points.append((float(angle_deg), float(torque_nm), float(elapsed_ms)))
        self._cut_plot_dirty = True
        self._update_sample_stats()

    def append_sensor_sample(self, force_n: float, torque_nm: float, timestamp_s: float | None = None) -> None:
        if timestamp_s is None:
            timestamp_s = time.monotonic() - self._sensor_time_origin
        self._sensor_points.append((float(timestamp_s), float(force_n), float(torque_nm)))
        self._sensor_plot_dirty = True

    def _update_sample_stats(self) -> None:
        lbl = self._find_child("sampleStatsLabel")
        if lbl is not None:
            lbl.setText(
                f"SDO {self._sdo_frames_count} 帧 · 贯入 {len(self._pen_points)} 点 · 剪切 {len(self._cut_points)} 点"
            )

    def get_pen_points(self) -> list[tuple[float, float, float]]:
        return list(self._pen_points)

    def get_cut_points(self) -> list[tuple[float, float, float]]:
        return list(self._cut_points)

    def reset_pen_curve(self) -> None:
        self._pen_points.clear()
        self._pen_plot_dirty = True
        self._update_sample_stats()
        self._pen_renderer.update(self._pen_points, force=True)

    def reset_cut_curve(self) -> None:
        self._cut_points.clear()
        self._cut_plot_dirty = True
        self._update_sample_stats()
        self._cut_renderer.update(self._cut_points, force=True)

    def reset_sensor_curve(self) -> None:
        self._sensor_points.clear()
        self._sensor_time_origin = time.monotonic()
        self._sensor_plot_dirty = True
        self._sensor_renderer.update(self._sensor_points, force=True)

    def set_curve_visible(self, which: str, visible: bool) -> None:
        visible = bool(visible)
        self._curve_visible[which] = visible
        if which == "pen":
            self.canvas_pen.setVisible(visible)
            if visible:
                self._pen_plot_dirty = True
        elif which == "cut":
            self.canvas_cut.setVisible(visible)
            if visible:
                self._cut_plot_dirty = True
        elif which == "sensor":
            self.canvas_sensor.setVisible(visible)
            if visible:
                self._sensor_plot_dirty = True
        if visible:
            self._flush_dirty_plots()
        self._schedule_layout_save()

    def _flush_dirty_plots(self) -> None:
        if self._pen_plot_dirty and self.canvas_pen.isVisible():
            if self._pen_renderer.update(self._pen_points):
                self._pen_plot_dirty = False
        if self._cut_plot_dirty and self.canvas_cut.isVisible():
            if self._cut_renderer.update(self._cut_points):
                self._cut_plot_dirty = False
        if self._sensor_plot_dirty and self.canvas_sensor.isVisible():
            if self._sensor_renderer.update(self._sensor_points):
                self._sensor_plot_dirty = False

    def append_log(self, text: str) -> None:
        self.log_edit.appendPlainText(f"{time.strftime('%H:%M:%S')}  {text}")

    def closeEvent(self, event) -> None:
        self._render_timer.stop()
        self._hold_timer.stop()
        self._layout_save_timer.stop()
        app = QApplication.instance()
        if app is not None:
            app.removeEventFilter(self)
        for name in PARAM_WIDGETS:
            widget = self._find_child(name)
            if widget is not None:
                self._settings.setValue(f"params/{name}", float(widget.value()))
        for name in PATH_WIDGETS:
            widget = self._find_child(name)
            if widget is not None:
                self._settings.setValue(f"paths/{name}", str(widget.text()))
        self._save_pen_drive_settings(sync=False)
        self.save_layout_settings(sync=False)
        self._save_vision_settings()
        super().closeEvent(event)

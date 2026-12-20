# -*- coding: utf-8 -*-
"""Interactive PySide6 Desktop Workbench for Camera-Vehicle Calibration & Visual Penetration.

Wraps the existing read-only hardware adapters and workflows (Functions 1-4):
- Bidirectional safety interlocks & automatic vision freeze/unfreeze (`SafetyInterlockGuard`).
- Function 2: Z-axis ground touch-off (`0.5 mm @ 3.0 mm/s`) & GP290 C7 taping hover (`s_ground - 1.5 mm`).
- Function 3: 3-stop automatic straight reverse sampling & closed-form Mount A `T_C2V` calibration.
- Function 4: Online visual-guided segmented alignment, blind-zone odom completion & 2-stage plunge.

Does NOT rewrite any serial, Modbus-RTU, CAN/SDO, or RealSense driver code.
"""

from __future__ import annotations

import argparse
from datetime import datetime
import json
import logging
import math
import os
from pathlib import Path
import sys
import threading
import time
from typing import Any, Callable

import cv2
import numpy as np

from PySide6.QtCore import QObject, Qt, QThread, QTimer, Signal, Slot
from PySide6.QtGui import (
    QColor,
    QFont,
    QFontDatabase,
    QIcon,
    QImage,
    QKeySequence,
    QMouseEvent,
    QPainter,
    QPen,
    QPixmap,
    QShortcut,
)
from PySide6.QtWidgets import (
    QAbstractItemView,
    QApplication,
    QCheckBox,
    QComboBox,
    QDoubleSpinBox,
    QFileDialog,
    QFrame,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QHeaderView,
    QInputDialog,
    QLabel,
    QLineEdit,
    QMainWindow,
    QMessageBox,
    QPlainTextEdit,
    QProgressBar,
    QPushButton,
    QScrollArea,
    QSizePolicy,
    QSpinBox,
    QSplitter,
    QStatusBar,
    QTableWidget,
    QTableWidgetItem,
    QTabWidget,
    QVBoxLayout,
    QWidget,
)

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from hand_eye_calibration.adapters import (
    AlignedRGBD,
    CameraAdapter,
    ChassisAdapter,
    ChassisOdomState,
    D455fImuHeadingAdapter,
    GuardedChassisController,
    GuardedPenController,
    ImuHeadingConfig,
    ImuHeadingState,
    MockImuHeadingAdapter,
    PenetrometerAdapter,
    PenStatus,
    SafetyInterlockError,
    SafetyInterlockGuard,
    SyntheticChessboardCamera,
    _read_ini_port_memory,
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
    save_calib_yaml,
    save_raw_stations_json,
    solve_mount_a_chessboard_extrinsics,
)
from hand_eye_calibration.geometry_utils import (
    deproject_pixel_to_cam_mm,
    intersect_ray_with_ground_plane,
    sample_roi_median_depth_mm,
    transform_points,
)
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

logger = logging.getLogger(__name__)

PROJECT_ROOT = Path(__file__).resolve().parent.parent
DEFAULT_CALIB_YAML = PROJECT_ROOT / "hand_eye_calibration" / "data" / "calib_mount_a.yaml"
DEFAULT_RAW_STATIONS_JSON = (
    PROJECT_ROOT / "hand_eye_calibration" / "data" / "raw_calib_stations.json"
)
DEFAULT_WORK_LOG_JSON = PROJECT_ROOT / "hand_eye_calibration" / "data" / "visual_penetration_log.json"
ICON_CANDIDATES = (
    PROJECT_ROOT / "fusion_control" / "picture" / "jlu.ico",
    PROJECT_ROOT / "fusion_control" / "picture" / "jlu.png",
)

DOT_GREEN = (
    "background-color:#00c853;border-radius:5px;"
    "min-width:10px;max-width:10px;min-height:10px;max-height:10px;"
)
DOT_RED = (
    "background-color:#ff5252;border-radius:5px;"
    "min-width:10px;max-width:10px;min-height:10px;max-height:10px;"
)
DOT_AMBER = (
    "background-color:#f59e0b;border-radius:5px;"
    "min-width:10px;max-width:10px;min-height:10px;max-height:10px;"
)
DOT_GRAY = (
    "background-color:#64748b;border-radius:5px;"
    "min-width:10px;max-width:10px;min-height:10px;max-height:10px;"
)

DARK_STYLE = """
QMainWindow, QWidget { background-color: #1c1c2e; color: #d0d5e0; font-family: "Microsoft YaHei UI", "Segoe UI Symbol", sans-serif; font-size: 12px; }
QGroupBox {
    background-color: #202136; color: #dce2ee; border: 1px solid #3a3a52;
    border-radius: 5px; margin-top: 10px; padding-top: 8px; font-weight: bold; font-size: 12px;
}
QGroupBox::title { subcontrol-origin: margin; left: 10px; padding: 0 6px; color: #2bd4db; }
QGroupBox#visionGroup { border-color: #26785e; }
QFrame#topHeaderFrame {
    background-color: #22233a; border: 1px solid #3a3a52; border-radius: 6px;
}
QFrame#kpiTile {
    background-color: #16172d; border: 1px solid #303352; border-radius: 5px;
}
QLabel { color: #cfd5e2; background: transparent; }
QLabel#brandTitleLabel { color: #2bd4db; font-weight: bold; font-size: 13px; }
QLabel#kpiValue { color: #49d5dc; font-family: Consolas, "Microsoft YaHei UI"; font-weight: bold; font-size: 12px; }
QLabel#kpiValue[state="warn"] { color: #fbbf24; }
QLabel#kpiValue[state="err"] { color: #ff6b6b; }
QLabel#kpiTitle { color: #94a3b8; font-size: 11px; }
QLabel#yawWarnBanner {
    background-color: #5c2b12; color: #fde68a; border: 1px solid #f59e0b;
    border-radius: 4px; padding: 5px 8px; font-weight: bold;
}
QLabel#strategyNote {
    background-color: #182238; color: #9ec8ff; border: 1px solid #2b456b;
    border-radius: 4px; padding: 4px 6px; font-size: 11px;
}
QPushButton {
    background-color: #2d2d46; color: #d8dde8; border: 1px solid #3f4260;
    border-radius: 4px; padding: 4px 8px; min-height: 25px; font-size: 12px;
}
QPushButton:hover { background-color: #3a3d5c; border-color: #14a3a8; }
QPushButton:pressed { background-color: #14a3a8; color: #ffffff; }
QPushButton:disabled { background-color: #1e1e32; color: #5b6075; border-color: #2b2c42; }
QPushButton#connectBtn { background-color: #1a6b3c; border-color: #28a745; color: #ffffff; font-weight: bold; }
QPushButton#connectBtn[connected="true"] { background-color: #6b2a2a; border-color: #dc3545; color: #ffffff; }
QPushButton#connectCamBtn { background-color: #16687a; border-color: #2295ad; color: #ffffff; font-weight: bold; }
QPushButton#connectCamBtn[connected="true"] { background-color: #6b2a2a; border-color: #dc3545; color: #ffffff; }
QPushButton#estopBtn { background-color: #8b2020; border-color: #dc3545; color: #ffffff; font-weight: bold; padding: 4px 12px; }
QPushButton#estopBtn:hover { background-color: #a82828; }
QPushButton#primaryActionBtn { background-color: #145c63; border-color: #16a6ad; color: #f4ffff; font-weight: bold; min-height: 28px; }
QPushButton#primaryActionBtn:hover { background-color: #18727b; }
QPushButton#confirmHoverRetractBtn[awaiting="true"] {
    background-color: #c87116; border-color: #fbbf24; color: #ffffff; font-weight: bold; min-height: 28px;
}
QPushButton#chassisDirBtn { background-color: #224b82; border-color: #3b72ba; color: #ffffff; font-weight: bold; }
QPushButton#chassisStopBtn { background-color: #7c2424; border-color: #dc3545; color: #ffffff; font-weight: bold; }
QPushButton#themeBtn { background-color: #364558; border-color: #556a82; color: #e2e8f0; }

QLineEdit, QDoubleSpinBox, QSpinBox, QComboBox, QPlainTextEdit {
    background-color: #12122a; color: #e6ebf5; border: 1px solid #3a3a52;
    border-radius: 4px; padding: 2px 6px; font-size: 12px;
}
QLineEdit, QDoubleSpinBox, QSpinBox, QComboBox { min-height: 24px; }
QLineEdit:focus, QDoubleSpinBox:focus, QComboBox:hover { border-color: #14a3a8; }
QComboBox QAbstractItemView {
    background-color: #1c1c2e; color: #d8dde8;
    selection-background-color: #14a3a8; selection-color: #ffffff;
}
QTabWidget::pane { border: 1px solid #3a3a52; border-radius: 4px; background: #1c1c2e; }
QTabBar::tab {
    background: #23243b; color: #a7b1c2; padding: 6px 12px; border: 1px solid #3a3a52;
    border-bottom: none; border-top-left-radius: 4px; border-top-right-radius: 4px; margin-right: 2px;
}
QTabBar::tab:selected { background: #145c63; color: #ffffff; font-weight: bold; }
QProgressBar {
    background-color: #12122a; border: 1px solid #3a3a52; border-radius: 4px;
    text-align: center; color: #ffffff; min-height: 18px;
}
QProgressBar::chunk { background-color: #14a3a8; border-radius: 3px; }
QTableWidget {
    background-color: #12122a; alternate-background-color: #181834;
    color: #e6ebf5; gridline-color: #303250; border: 1px solid #3a3a52; font-size: 12px;
}
QTableWidget QLineEdit {
    padding: 0px 2px; min-height: 18px;
}
QHeaderView::section {
    background-color: #23233b; color: #5ce1e6; border: 1px solid #3a3a52;
    padding: 4px; font-weight: bold; font-size: 11px;
}
QScrollArea { border: none; background: transparent; }
QSplitter::handle { background: #2c2e48; }
QStatusBar { background-color: #151526; color: #a8b4c4; border-top: 1px solid #2e2e46; }
"""

LIGHT_STYLE = """
QMainWindow, QWidget { background-color: #eef2f6; color: #263442; font-family: "Microsoft YaHei UI", "Segoe UI Symbol", sans-serif; font-size: 12px; }
QGroupBox {
    background-color: #f8fafc; color: #263442; border: 1px solid #aebdca;
    border-radius: 5px; margin-top: 10px; padding-top: 8px; font-weight: bold; font-size: 12px;
}
QGroupBox::title { subcontrol-origin: margin; left: 10px; padding: 0 6px; color: #087f8c; }
QGroupBox#visionGroup { border-color: #3f9c7e; }
QFrame#topHeaderFrame {
    background-color: #f8fafc; border: 1px solid #aebdca; border-radius: 6px;
}
QFrame#kpiTile {
    background-color: #ffffff; border: 1px solid #c6d2de; border-radius: 5px;
}
QLabel { color: #334454; background: transparent; }
QLabel#brandTitleLabel { color: #087f8c; font-weight: bold; font-size: 13px; }
QLabel#kpiValue { color: #0b6e78; font-family: Consolas, "Microsoft YaHei UI"; font-weight: bold; font-size: 12px; }
QLabel#kpiValue[state="warn"] { color: #b45309; }
QLabel#kpiValue[state="err"] { color: #b91c1c; }
QLabel#kpiTitle { color: #64748b; font-size: 11px; }
QLabel#yawWarnBanner {
    background-color: #fef3c7; color: #92400e; border: 1px solid #d97706;
    border-radius: 4px; padding: 5px 8px; font-weight: bold;
}
QLabel#strategyNote {
    background-color: #e0f2fe; color: #075985; border: 1px solid #7dd3fc;
    border-radius: 4px; padding: 4px 6px; font-size: 11px;
}
QPushButton {
    background-color: #e1e8ef; color: #263442; border: 1px solid #aebdca;
    border-radius: 4px; padding: 4px 8px; min-height: 25px; font-size: 12px;
}
QPushButton:hover { background-color: #d2e4ea; border-color: #0796a3; }
QPushButton:pressed { background-color: #0796a3; color: #ffffff; }
QPushButton:disabled { background-color: #edf1f4; color: #9aa7b2; border-color: #d2dae1; }
QPushButton#connectBtn { background-color: #218c4e; border-color: #18723e; color: #ffffff; font-weight: bold; }
QPushButton#connectBtn[connected="true"] { background-color: #b64242; border-color: #962f2f; color: #ffffff; }
QPushButton#connectCamBtn { background-color: #197a90; border-color: #136072; color: #ffffff; font-weight: bold; }
QPushButton#connectCamBtn[connected="true"] { background-color: #b64242; border-color: #962f2f; color: #ffffff; }
QPushButton#estopBtn { background-color: #bd3434; border-color: #962424; color: #ffffff; font-weight: bold; padding: 4px 12px; }
QPushButton#primaryActionBtn { background-color: #148c91; border-color: #08767b; color: #ffffff; font-weight: bold; min-height: 28px; }
QPushButton#confirmHoverRetractBtn[awaiting="true"] {
    background-color: #d97706; border-color: #b45309; color: #ffffff; font-weight: bold; min-height: 28px;
}
QPushButton#chassisDirBtn { background-color: #1d4ed8; border-color: #1e40af; color: #ffffff; font-weight: bold; }
QPushButton#chassisStopBtn { background-color: #bd3434; border-color: #962424; color: #ffffff; font-weight: bold; }

QLineEdit, QDoubleSpinBox, QSpinBox, QComboBox, QPlainTextEdit {
    background-color: #ffffff; color: #1e293b; border: 1px solid #aebdca;
    border-radius: 4px; padding: 2px 6px; font-size: 12px;
}
QLineEdit, QDoubleSpinBox, QSpinBox, QComboBox { min-height: 24px; }
QComboBox QAbstractItemView {
    background-color: #ffffff; color: #1e293b;
    selection-background-color: #087f8c; selection-color: #ffffff;
}
QTabWidget::pane { border: 1px solid #aebdca; border-radius: 4px; background: #eef2f6; }
QTabBar::tab {
    background: #dce3ea; color: #334155; padding: 6px 12px; border: 1px solid #aebdca;
    border-bottom: none; border-top-left-radius: 4px; border-top-right-radius: 4px; margin-right: 2px;
}
QTabBar::tab:selected { background: #087f8c; color: #ffffff; font-weight: bold; }
QProgressBar {
    background-color: #ffffff; border: 1px solid #aebdca; border-radius: 4px;
    text-align: center; color: #1e293b; min-height: 18px;
}
QProgressBar::chunk { background-color: #087f8c; border-radius: 3px; }
QTableWidget {
    background-color: #ffffff; alternate-background-color: #f1f5f9;
    color: #1e293b; gridline-color: #cbd5e1; border: 1px solid #aebdca; font-size: 12px;
}
QTableWidget QLineEdit {
    padding: 0px 2px; min-height: 18px;
}
QHeaderView::section {
    background-color: #e2e8f0; color: #0f766e; border: 1px solid #cbd5e1;
    padding: 4px; font-weight: bold; font-size: 11px;
}
QScrollArea { border: none; background: transparent; }
QSplitter::handle { background: #cbd5e1; }
QStatusBar { background-color: #e2e8f0; color: #334155; border-top: 1px solid #cbd5e1; }
"""


def ensure_offscreen_chinese_fonts(app: QApplication) -> None:
    """Register Windows Microsoft YaHei fonts when running under Qt offscreen QPA."""
    if os.environ.get("QT_QPA_PLATFORM", "").lower() != "offscreen":
        return
    for fp in (r"C:\Windows\Fonts\msyh.ttc", r"C:\Windows\Fonts\msyhbd.ttc"):
        if os.path.isfile(fp):
            QFontDatabase.addApplicationFont(fp)
    app.setFont(QFont("Microsoft YaHei UI", 9))


def _set_dot(label: QLabel, style: str) -> None:
    label.setStyleSheet(style)


def _refresh_widget_style(widget: QWidget) -> None:
    st = widget.style()
    st.unpolish(widget)
    st.polish(widget)
    widget.update()


def _paint_hud_banner(qimg: QImage, lines: list[tuple[str, QColor]], frozen: bool) -> None:
    """Paint crisp UTF-8 Chinese/ASCII HUD overlays onto QImage without OpenCV font limits."""
    painter = QPainter(qimg)
    painter.setRenderHint(QPainter.Antialiasing, True)
    font = QFont("Microsoft YaHei UI", 10, QFont.Bold)
    painter.setFont(font)

    y_top = 8
    if frozen:
        painter.fillRect(0, 0, qimg.width(), 38, QColor(180, 83, 9, 215))
        painter.setPen(QColor(255, 251, 235))
        painter.drawText(
            12,
            25,
            "VISION FROZEN · 视觉已冻结（探头离开顶零点保护中，禁止底盘移动与视觉纠偏）",
        )
        y_top = 46

    if lines:
        box_h = 22 * len(lines) + 10
        box_w = min(680, qimg.width() - 20)
        painter.fillRect(10, y_top, box_w, box_h, QColor(15, 23, 42, 185))
        painter.setPen(QPen(QColor(20, 163, 168), 1))
        painter.drawRect(10, y_top, box_w, box_h)
        for idx, (text, color) in enumerate(lines):
            painter.setPen(color)
            painter.drawText(18, y_top + 20 + idx * 22, text)

    painter.end()


def prepare_rgbd_overlay_payload(
    rgbd: AlignedRGBD,
    *,
    view_mode: str = "color",
    show_overlay: bool = True,
    calib_data: dict[str, Any] | None = None,
    vision_frozen: bool = False,
    pre_grid: np.ndarray | None = None,
    pre_uv: tuple[float, float] | None = None,
    overlay_est: dict[str, Any] | None = None,
    ref_row: int = 0,
    ref_col: int = 7,
    selected_target: dict[str, Any] | None = None,
    show_corner_indices: bool = True,
) -> tuple[np.ndarray, str, dict[str, Any], list[tuple[str, QColor]], bool]:
    """OpenCV-only RGB-D overlay preparation (safe for background worker threads)."""
    if view_mode == "depth":
        depth = np.nan_to_num(rgbd.depth_mm, nan=0.0, posinf=0.0, neginf=0.0)
        valid = (depth >= 150.0) & (depth <= 2000.0)
        norm = np.clip((depth - 150.0) / (2000.0 - 150.0) * 255.0, 0, 255).astype(np.uint8)
        canvas = cv2.applyColorMap(norm, cv2.COLORMAP_TURBO)
        canvas[~valid] = (20, 22, 32)
    else:
        canvas = rgbd.color_bgr.copy()

    grid = pre_grid
    if show_overlay and grid is None and pre_uv is None:
        det = detect_and_reorder_chessboard_11x8(rgbd.color_bgr, cols=11, rows=8)
        if det is not None:
            grid = det[0]

    hud_lines: list[tuple[str, QColor]] = []
    diag: dict[str, Any] = {"detected": False}
    if grid is not None:
        diag["grid"] = grid
    info_str = f"帧 #{rgbd.frame_number} · 未检出 GP290 11×8"
    board_z_mm = float(calib_data.get("board_thickness_mm") or 0.0) if calib_data is not None else 0.0

    if grid is not None and grid.shape == (8, 11, 2):
        diag["detected"] = True
        rows, cols, _ = grid.shape
        for r in range(rows):
            for c in range(cols):
                u_i, v_i = int(round(grid[r, c, 0])), int(round(grid[r, c, 1]))
                color = (0, 230, 120) if r == 0 else (255, 200, 60)
                cv2.circle(canvas, (u_i, v_i), 3, color, -1, cv2.LINE_AA)

        # Row 0 (col 0 -> col 10) & Col 0 (row 0 -> row 7) orientation arrows
        p00 = tuple(np.round(grid[0, 0]).astype(int))
        p0e = tuple(np.round(grid[0, -1]).astype(int))
        pe0 = tuple(np.round(grid[-1, 0]).astype(int))
        cv2.arrowedLine(canvas, p00, p0e, (255, 255, 0), 2, cv2.LINE_AA, tipLength=0.06)
        cv2.arrowedLine(canvas, p00, pe0, (0, 255, 255), 2, cv2.LINE_AA, tipLength=0.06)

        if show_corner_indices:
            img_h, img_w = canvas.shape[:2]
            for c_idx in range(cols):
                cu = int(round(grid[0, c_idx, 0]))
                cv_px = int(round(grid[0, c_idx, 1]))
                tx = max(2, min(img_w - 28, cu - 8))
                ty = min(img_h - 4, max(14, cv_px + 16))
                cv2.putText(
                    canvas, f"c{c_idx}", (tx, ty), cv2.FONT_HERSHEY_SIMPLEX, 0.36, (0, 230, 120), 1, cv2.LINE_AA
                )
            for r_idx in range(rows):
                ru = int(round(grid[r_idx, 0, 0]))
                rv_px = int(round(grid[r_idx, 0, 1]))
                tx = max(2, min(img_w - 26, ru - 24))
                ty = max(12, min(img_h - 4, rv_px + 4))
                cv2.putText(
                    canvas, f"r{r_idx}", (tx, ty), cv2.FONT_HERSHEY_SIMPLEX, 0.36, (255, 220, 100), 1, cv2.LINE_AA
                )

        # Reference corner highlight (default C7 row=0, col=7)
        rr = max(0, min(rows - 1, int(ref_row)))
        rc = max(0, min(cols - 1, int(ref_col)))
        ref_lbl = "C7(r0,c7)" if (rr == 0 and rc == 7) else f"Ref(r{rr},c{rc})"
        c7_u, c7_v = float(grid[rr, rc, 0]), float(grid[rr, rc, 1])
        c7_pt = (int(round(c7_u)), int(round(c7_v)))
        cv2.circle(canvas, c7_pt, 12, (255, 0, 255), 2, cv2.LINE_AA)
        cv2.drawMarker(canvas, c7_pt, (255, 0, 255), cv2.MARKER_CROSS, 22, 2, cv2.LINE_AA)
        cv2.putText(
            canvas,
            ref_lbl,
            (c7_pt[0] + 12, max(20, c7_pt[1] - 10)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.55,
            (255, 0, 255),
            2,
            cv2.LINE_AA,
        )

        med_d, _ = sample_roi_median_depth_mm(
            rgbd.depth_mm, c7_u, c7_v, roi_size=7, min_mm=150.0, max_mm=2000.0
        )
        diag["c7_uv"] = (c7_u, c7_v)
        diag["c7_depth_mm"] = med_d
        depth_txt = f"{med_d:.1f} mm" if med_d is not None else "无效"
        short_lbl = "C7" if (rr == 0 and rc == 7) else f"R{rr}C{rc}"
        info_str = f"已检出 11×8 · {short_lbl}=({c7_u:.1f}, {c7_v:.1f}) · 深度={depth_txt}"
        hud_lines.append((info_str, QColor(94, 234, 212)))

        if calib_data is not None and "T_C2V" in calib_data:
            T_C2V = np.asarray(calib_data["T_C2V"], dtype=np.float64)
            intr = rgbd.to_intrinsics()
            if med_d is not None:
                p_c = deproject_pixel_to_cam_mm(c7_u, c7_v, med_d, intr)
                p_v = transform_points(T_C2V, p_c)
                z_dev = float(p_v[2]) - board_z_mm
                diag["z_dev_mm"] = z_dev
                if abs(z_dev) > 10.0:
                    cv2.rectangle(canvas, (3, 3), (canvas.shape[1] - 4, canvas.shape[0] - 4), (0, 0, 255), 5)
                    hud_lines.append(
                        (f"异物遮挡警告: |Z_V|={abs(z_dev):.2f} mm > 10.0 mm", QColor(248, 113, 113))
                    )
            ray_res = intersect_ray_with_ground_plane(
                c7_u, c7_v, intr, T_C2V, plane_z_mm=board_z_mm
            )
            if ray_res["valid"]:
                pt_v = ray_res["pt_v_mm"]
                diag["dx_mm"] = float(pt_v[0])
                diag["dy_mm"] = float(pt_v[1])
                hud_lines.append(
                    (f"射线交板 {{V}}: dx={pt_v[0]:+.1f} mm, dy={pt_v[1]:+.1f} mm", QColor(147, 197, 253))
                )
    elif pre_uv is not None and show_overlay:
        c7_u, c7_v = float(pre_uv[0]), float(pre_uv[1])
        c7_pt = (int(round(c7_u)), int(round(c7_v)))
        cv2.circle(canvas, c7_pt, 12, (255, 0, 255), 2, cv2.LINE_AA)
        cv2.drawMarker(canvas, c7_pt, (255, 0, 255), cv2.MARKER_CROSS, 22, 2, cv2.LINE_AA)
        cv2.putText(
            canvas,
            "C7(r0,c7)",
            (c7_pt[0] + 12, max(20, c7_pt[1] - 10)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.55,
            (255, 0, 255),
            2,
            cv2.LINE_AA,
        )
        diag["detected"] = True
        diag["c7_uv"] = (c7_u, c7_v)
        if overlay_est is not None and overlay_est.get("accepted"):
            dx = float(overlay_est.get("dx_mm", 0.0))
            dy = float(overlay_est.get("dy_mm", 0.0))
            zdev = float(overlay_est.get("z_dev_mm", 0.0))
            diag["dx_mm"] = dx
            diag["dy_mm"] = dy
            diag["z_dev_mm"] = zdev
            info_str = f"追踪 C7=({c7_u:.1f}, {c7_v:.1f}) · dx={dx:+.1f} mm, dy={dy:+.1f} mm"
            hud_lines.append((info_str, QColor(94, 234, 212)))
            hud_lines.append((f"Z_V 偏差={zdev:+.2f} mm (阈值 ±10.0 mm)", QColor(147, 197, 253)))
        elif overlay_est is not None and overlay_est.get("anomaly"):
            cv2.rectangle(canvas, (3, 3), (canvas.shape[1] - 4, canvas.shape[0] - 4), (0, 0, 255), 5)
            hud_lines.append((str(overlay_est.get("reason", "异物遮挡拦截")), QColor(248, 113, 113)))
    elif overlay_est is not None and overlay_est.get("anomaly"):
        cv2.rectangle(canvas, (3, 3), (canvas.shape[1] - 4, canvas.shape[0] - 4), (0, 0, 255), 5)
        hud_lines.append((str(overlay_est.get("reason", "异物遮挡拦截")), QColor(248, 113, 113)))

    if show_overlay and selected_target is not None:
        t_kind = selected_target.get("kind")
        tu: float | None = None
        tv: float | None = None
        t_lbl = "TARGET"
        t_row = selected_target.get("row")
        t_col = selected_target.get("col")
        if t_kind == "corner" and t_row is not None and t_col is not None:
            tr, tc = int(t_row), int(t_col)
            if grid is not None and grid.shape == (8, 11, 2) and 0 <= tr < 8 and 0 <= tc < 11:
                tu, tv = float(grid[tr, tc, 0]), float(grid[tr, tc, 1])
                t_lbl = f"TARGET(r{tr},c{tc})"
            else:
                diag["selected_target"] = {
                    "valid": False,
                    "kind": "corner",
                    "row": tr,
                    "col": tc,
                    "reason": "corner_not_detected",
                }
        elif t_kind == "pixel" and selected_target.get("u") is not None and selected_target.get("v") is not None:
            tu, tv = float(selected_target["u"]), float(selected_target["v"])
            t_lbl = "TARGET(px)"

        if tu is not None and tv is not None:
            t_pt = (int(round(tu)), int(round(tv)))
            cv2.circle(canvas, t_pt, 15, (0, 255, 255), 2, cv2.LINE_AA)
            cv2.drawMarker(canvas, t_pt, (0, 220, 255), cv2.MARKER_TILTED_CROSS, 24, 2, cv2.LINE_AA)
            lbl_x = min(max(6, t_pt[0] + 16), max(6, canvas.shape[1] - 135))
            lbl_y = max(24, t_pt[1] + 22 if t_pt[1] < canvas.shape[0] - 28 else t_pt[1] - 12)
            cv2.putText(
                canvas,
                t_lbl,
                (lbl_x, lbl_y),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.55,
                (0, 255, 255),
                2,
                cv2.LINE_AA,
            )
            if calib_data is not None and "T_C2V" in calib_data:
                t_res = compute_board_target_in_vehicle(
                    tu, tv, rgbd, calib_data, use_board_plane=True
                )
                diag["selected_target"] = {
                    **t_res,
                    "kind": t_kind,
                    "row": t_row,
                    "col": t_col,
                }
                if t_res["valid"]:
                    dz_val = float(t_res.get("dz_mm") or 0.0)
                    hud_lines.append(
                        (
                            f"选中目标 {t_lbl} -> 3D(V)=({t_res['dx_mm']:+.1f}, {t_res['dy_mm']:+.1f}, {dz_val:+.1f}) mm · 底盘需前移 {t_res['dx_mm']:+.1f} mm",
                            QColor(253, 224, 71),
                        )
                    )
            else:
                diag["selected_target"] = {
                    "valid": False,
                    "kind": t_kind,
                    "row": t_row,
                    "col": t_col,
                    "uv_px": (tu, tv),
                    "reason": "calib_not_loaded",
                }

    rgb = np.ascontiguousarray(cv2.cvtColor(canvas, cv2.COLOR_BGR2RGB))
    return rgb, info_str, diag, hud_lines, bool(vision_frozen)


def rgb_overlay_payload_to_qimage(
    rgb: np.ndarray,
    hud_lines: list[tuple[str, QColor]],
    vision_frozen: bool,
) -> QImage:
    """Convert contiguous RGB array + HUD text to QImage on the Qt GUI thread."""
    h, w, ch = rgb.shape
    qimg = QImage(rgb.data, w, h, ch * w, QImage.Format_RGB888).copy()
    _paint_hud_banner(qimg, hud_lines, vision_frozen)
    return qimg


def render_rgbd_overlay_image(
    rgbd: AlignedRGBD,
    *,
    view_mode: str = "color",
    show_overlay: bool = True,
    calib_data: dict[str, Any] | None = None,
    vision_frozen: bool = False,
    pre_grid: np.ndarray | None = None,
    overlay_est: dict[str, Any] | None = None,
) -> tuple[QImage, str, dict[str, Any]]:
    """Render color or colormapped depth with GP290 11x8 / C7 / frozen HUD overlays into QImage."""
    rgb, info_str, diag, hud_lines, frozen = prepare_rgbd_overlay_payload(
        rgbd,
        view_mode=view_mode,
        show_overlay=show_overlay,
        calib_data=calib_data,
        vision_frozen=vision_frozen,
        pre_grid=pre_grid,
        overlay_est=overlay_est,
    )
    qimg = rgb_overlay_payload_to_qimage(rgb, hud_lines, frozen)
    return qimg, info_str, diag


class VideoCanvasLabel(QWidget):
    """Aspect-preserving image canvas supporting left-click inverse mapping to image `(u, v)`."""

    clicked_image_uv = Signal(float, float)

    def __init__(self, placeholder: str = "点击顶部“连接相机”后显示对齐 RGB-D 画面", parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self._pixmap: QPixmap | None = None
        self._orig_size: tuple[int, int] | None = None
        self._draw_rect: tuple[int, int, int, int] | None = None
        self._placeholder = placeholder
        self.setMinimumSize(460, 260)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)

    def set_image(self, qimg: QImage) -> None:
        if qimg.isNull():
            self.clear_image()
            return
        self._orig_size = (int(qimg.width()), int(qimg.height()))
        self._pixmap = QPixmap.fromImage(qimg)
        self._draw_rect = self._compute_draw_rect()
        self.setCursor(Qt.CrossCursor)
        self.update()

    def clear_image(self, placeholder: str | None = None) -> None:
        self._pixmap = None
        self._orig_size = None
        self._draw_rect = None
        if placeholder is not None:
            self._placeholder = placeholder
        self.setCursor(Qt.ArrowCursor)
        self.update()

    def has_pixmap(self) -> bool:
        return self._pixmap is not None and not self._pixmap.isNull()

    def _compute_draw_rect(self) -> tuple[int, int, int, int] | None:
        if self._pixmap is None or self._pixmap.isNull() or self._orig_size is None:
            return None
        ww, wh = self.width(), self.height()
        if ww <= 0 or wh <= 0:
            return None
        scaled = self._pixmap.scaled(self.size(), Qt.KeepAspectRatio, Qt.SmoothTransformation)
        sw, sh = int(scaled.width()), int(scaled.height())
        if sw <= 0 or sh <= 0:
            return None
        x = (ww - sw) // 2
        y = (wh - sh) // 2
        return (x, y, sw, sh)

    def map_widget_pos_to_image_uv(self, wx: float, wy: float) -> tuple[float, float] | None:
        rect = self._compute_draw_rect() if self._draw_rect is None else self._draw_rect
        if rect is None or self._orig_size is None:
            return None
        x0, y0, sw, sh = rect
        ow, oh = self._orig_size
        if sw <= 0 or sh <= 0 or ow <= 0 or oh <= 0:
            return None
        if wx < x0 or wx >= x0 + sw or wy < y0 or wy >= y0 + sh:
            return None
        u = max(0.0, min(float(ow) - 1e-3, (float(wx) - x0) * (float(ow) / float(sw))))
        v = max(0.0, min(float(oh) - 1e-3, (float(wy) - y0) * (float(oh) / float(sh))))
        return u, v

    def resizeEvent(self, event) -> None:  # noqa: N802
        self._draw_rect = self._compute_draw_rect()
        super().resizeEvent(event)

    def mousePressEvent(self, event: QMouseEvent) -> None:  # noqa: N802
        if event.button() == Qt.LeftButton:
            pos = event.position()
            uv = self.map_widget_pos_to_image_uv(float(pos.x()), float(pos.y()))
            if uv is not None:
                self.clicked_image_uv.emit(uv[0], uv[1])
        super().mousePressEvent(event)

    def paintEvent(self, event) -> None:  # noqa: N802
        painter = QPainter(self)
        painter.fillRect(self.rect(), QColor(12, 14, 24))
        if self._pixmap is not None and not self._pixmap.isNull():
            scaled = self._pixmap.scaled(
                self.size(), Qt.KeepAspectRatio, Qt.SmoothTransformation
            )
            x = (self.width() - scaled.width()) // 2
            y = (self.height() - scaled.height()) // 2
            self._draw_rect = (x, y, scaled.width(), scaled.height())
            painter.drawPixmap(x, y, scaled)
        else:
            self._draw_rect = None
            painter.setPen(QColor(148, 163, 184))
            painter.drawText(self.rect(), Qt.AlignCenter, self._placeholder)
        painter.end()


class _PreviewThread(QThread):
    """Non-blocking background preview & chessboard overlay detector thread."""

    payload_ready = Signal(object, str, object, object, bool)

    def __init__(self, window: "HandEyeCalibrationWindow", stop_event: threading.Event) -> None:
        super().__init__(window)
        self._win = window
        self._stop = stop_event

    def run(self) -> None:
        while not self._stop.is_set():
            if (
                not self._win._worker_owns_camera
                and self._win._cam_connected
                and self._win.cam_ad is not None
            ):
                try:
                    with self._win._cam_lock:
                        rgbd = self._win.cam_ad.get_aligned_rgbd(timeout_ms=200)
                    params = self._win._snapshot_preview_params()
                    rgb, info_str, diag, hud_lines, frozen = prepare_rgbd_overlay_payload(
                        rgbd,
                        view_mode=params["view_mode"],
                        show_overlay=params["show_overlay"],
                        calib_data=params["calib_data"],
                        vision_frozen=params["vision_frozen"],
                        ref_row=params["ref_row"],
                        ref_col=params["ref_col"],
                        selected_target=params["selected_target"],
                        show_corner_indices=params["show_corner_indices"],
                    )
                    grid_arr = diag.pop("grid", None)
                    if not self._stop.is_set() and self._win._cam_connected:
                        self._win._cache_preview_state(rgbd, grid_arr)
                        self.payload_ready.emit(rgb, info_str, diag, hud_lines, frozen)
                except Exception:
                    pass
            if self._stop.wait(timeout=0.12):
                break


class _TaskWorker(QThread):
    """Background execution thread for blocking robot/camera motions."""

    log_msg = Signal(str, str)
    progress_ready = Signal(object)
    frame_ready = Signal(object, str, object, object, bool)
    ruler_prompt_requested = Signal(float)
    hover_wait_started = Signal(float, float)
    finished_ok = Signal(str, object)
    finished_err = Signal(str, str, bool)

    def __init__(self, task_name: str, fn: Callable[["_TaskWorker"], Any], parent: QObject | None = None) -> None:
        super().__init__(parent)
        self.task_name = task_name
        self._fn = fn

    def run(self) -> None:
        try:
            res = self._fn(self)
            self.finished_ok.emit(self.task_name, res)
        except Exception as exc:
            is_interlock = isinstance(exc, SafetyInterlockError)
            self.finished_err.emit(self.task_name, str(exc), is_interlock)


class HandEyeCalibrationWindow(QMainWindow):
    """PySide6 Interactive GUI for Mount A Calibration (Fn 1-3) and Visual Penetration (Fn 4)."""

    def __init__(
        self,
        *,
        mock_default: bool = False,
        initial_calib_path: str | Path | None = None,
        theme: str = "dark",
        parent: QWidget | None = None,
    ) -> None:
        super().__init__(parent)
        self.setWindowTitle("RoverStudio · 眼在手上装法 A 标定与视觉对位贯入控制台")
        for ico in ICON_CANDIDATES:
            if ico.is_file():
                self.setWindowIcon(QIcon(str(ico)))
                break

        self._theme = theme if theme in ("dark", "light") else "dark"
        self.interactive_dialogs = True
        self._hw_connected = False
        self._cam_connected = False
        self._is_mock = bool(mock_default)
        self._worker: _TaskWorker | None = None
        self._task_active = False
        self._worker_owns_camera = False
        self._abort_event = threading.Event()
        self._cam_lock = threading.RLock()

        # Cross-thread interactive prompt bridges
        self._ruler_event = threading.Event()
        self._ruler_reply: str = ""
        self._hover_event = threading.Event()
        self._awaiting_hover_confirm = False

        # Hardware / adapter handles
        self.chassis_backend: Any = None
        self.pen_backend: Any = None
        self.cam_backend: Any = None
        self.imu_backend: Any = None
        self._imu_cfg = ImuHeadingConfig(enabled=False)
        self.chassis_ad: ChassisAdapter | None = None
        self.pen_ad: PenetrometerAdapter | None = None
        self.cam_ad: CameraAdapter | None = None
        self.guard: SafetyInterlockGuard | None = None
        self.guarded_chassis: GuardedChassisController | None = None
        self.guarded_pen: GuardedPenController | None = None
        self._calib_data: dict[str, Any] | None = None
        self._captured_stations: list[dict[str, Any]] = []
        self._syncing_station_table = False
        self._mock_cam_pose: tuple[float, float, float] = (-350.0, 0.0, 0.0)
        self._preview_lock = threading.RLock()
        self._latest_preview_rgbd: AlignedRGBD | None = None
        self._latest_preview_grid: np.ndarray | None = None
        self._recognized_board: dict[str, Any] | None = None
        self._selected_target: dict[str, Any] | None = None
        self._last_target_xyz: dict[str, Any] | None = None
        self._last_warned_stale_wheels: tuple[str, ...] = ()

        self._build_ui()
        self._apply_theme(self._theme)
        self.refresh_serial_ports()

        self._telemetry_timer = QTimer(self)
        self._telemetry_timer.setInterval(100)
        self._telemetry_timer.timeout.connect(self._on_telemetry_tick)

        self._preview_stop = threading.Event()
        self._preview_thread: _PreviewThread | None = None
        self._step_hook: Callable[[float], None] | None = None

        self._last_sim_t = time.monotonic()
        self.resize(1520, 920)
        self.setMinimumSize(1200, 740)

        if initial_calib_path:
            self.calibLoadEdit.setText(str(initial_calib_path))
            if Path(initial_calib_path).is_file():
                self.load_calib_file(Path(initial_calib_path))

        self._update_controls_state()

    @property
    def _connected(self) -> bool:
        """True when either serial hardware (chassis/Z-axis) or the camera is connected."""
        return bool(self._hw_connected or self._cam_connected)

    def _get_mock_pose(self) -> tuple[float, float, float]:
        be = self.chassis_backend
        if isinstance(be, MockChassisBridge):
            return be.get_true_pose()
        return self._mock_cam_pose

    def _get_mock_wz(self) -> float:
        be = self.chassis_backend
        if isinstance(be, MockChassisBridge):
            return be.get_true_wz()
        return 0.0

    # ------------------------------------------------------------------
    # UI Construction
    # ------------------------------------------------------------------

    def _build_ui(self) -> None:
        central = QWidget(self)
        self.setCentralWidget(central)
        root = QVBoxLayout(central)
        root.setContentsMargins(8, 8, 8, 6)
        root.setSpacing(6)

        root.addWidget(self._build_header_frame())

        self.mainSplitter = QSplitter(Qt.Horizontal, central)
        self.mainSplitter.setChildrenCollapsible(False)

        self.leftTabs = self._build_left_tabs()
        self.leftTabs.setMinimumWidth(475)
        self.leftTabs.setMaximumWidth(570)
        self.mainSplitter.addWidget(self.leftTabs)

        self.rightSplitter = QSplitter(Qt.Vertical, self.mainSplitter)
        self.rightSplitter.setChildrenCollapsible(False)
        self.rightSplitter.addWidget(self._build_vision_group())
        self.rightSplitter.addWidget(self._build_results_tabs())
        self.rightSplitter.setSizes([540, 300])
        self.mainSplitter.addWidget(self.rightSplitter)
        self.mainSplitter.setSizes([505, 1000])

        root.addWidget(self.mainSplitter, stretch=1)

        status_bar = QStatusBar(self)
        self.setStatusBar(status_bar)
        self.statusBar().showMessage("就绪：可分别点击 [连接底盘/Z轴] 或 [连接相机]（或勾选离线仿真 Mock）。")

        QShortcut(QKeySequence("Esc"), self, self.trigger_estop)
        QShortcut(QKeySequence("F11"), self, self._toggle_fullscreen)

    def _build_header_frame(self) -> QFrame:
        frame = QFrame(self)
        frame.setObjectName("topHeaderFrame")
        vbox = QVBoxLayout(frame)
        vbox.setContentsMargins(8, 6, 8, 6)
        vbox.setSpacing(6)

        # Row 1: connection + port selection + global E-STOP
        row1 = QHBoxLayout()
        row1.setSpacing(5)
        title = QLabel("RoverStudio · 手眼标定", frame)
        title.setObjectName("brandTitleLabel")
        row1.addWidget(title)

        self.mockCheck = QCheckBox("离线仿真 (Mock)", frame)
        self.mockCheck.setChecked(self._is_mock)
        self.mockCheck.toggled.connect(self._on_mock_toggled)
        row1.addWidget(self.mockCheck)

        row1.addWidget(QLabel("底盘:", frame))
        self.chassisPortCombo = QComboBox(frame)
        self.chassisPortCombo.setMinimumWidth(115)
        self.chassisPortCombo.setMaximumWidth(175)
        self.chassisPortCombo.setSizeAdjustPolicy(QComboBox.AdjustToMinimumContentsLengthWithIcon)
        self.chassisPortCombo.setEditable(True)
        row1.addWidget(self.chassisPortCombo)

        row1.addWidget(QLabel("Z轴:", frame))
        self.penPortCombo = QComboBox(frame)
        self.penPortCombo.setMinimumWidth(115)
        self.penPortCombo.setMaximumWidth(175)
        self.penPortCombo.setSizeAdjustPolicy(QComboBox.AdjustToMinimumContentsLengthWithIcon)
        self.penPortCombo.setEditable(True)
        row1.addWidget(self.penPortCombo)

        self.refreshPortsBtn = QPushButton("刷新串口", frame)
        self.refreshPortsBtn.clicked.connect(self.refresh_serial_ports)
        row1.addWidget(self.refreshPortsBtn)

        self.connectBtn = QPushButton("连接底盘/Z轴", frame)
        self.connectBtn.setObjectName("connectBtn")
        self.connectBtn.setProperty("connected", "false")
        self.connectBtn.setToolTip(
            "独立连接/断开底盘与 Z 轴串口（离线仿真模式连接虚拟底盘与 Z 轴），不影响相机连接"
        )
        self.connectBtn.clicked.connect(self.toggle_hardware_connection)
        row1.addWidget(self.connectBtn)

        self.connectCamBtn = QPushButton("连接相机", frame)
        self.connectCamBtn.setObjectName("connectCamBtn")
        self.connectCamBtn.setProperty("connected", "false")
        self.connectCamBtn.setToolTip(
            "独立连接/断开 RealSense D455F 相机（含内嵌 IMU；离线仿真模式连接合成标定板相机），不影响底盘/Z轴串口"
        )
        self.connectCamBtn.clicked.connect(self.toggle_camera_connection)
        row1.addWidget(self.connectCamBtn)

        self.estopBtn = QPushButton("■ 全局急停 (Esc)", frame)
        self.estopBtn.setObjectName("estopBtn")
        self.estopBtn.clicked.connect(self.trigger_estop)
        row1.addWidget(self.estopBtn)

        self.themeBtn = QPushButton("明暗切换", frame)
        self.themeBtn.setObjectName("themeBtn")
        self.themeBtn.clicked.connect(self.toggle_theme)
        row1.addWidget(self.themeBtn)
        row1.addStretch(1)
        vbox.addLayout(row1)

        # Row 2: Live telemetry & interlock KPI tiles
        row2 = QHBoxLayout()
        row2.setSpacing(6)
        self.tileChassisDot, self.tileChassisVal = self._make_kpi_tile(
            row2, "底盘里程计 / 状态", "未连接"
        )
        self.tilePenDot, self.tilePenVal = self._make_kpi_tile(
            row2, "Z 轴行程 / 限位", "未连接"
        )
        self.tileInterlockDot, self.tileInterlockVal = self._make_kpi_tile(
            row2, "双向安全互锁", "已关闭 (自由控制)"
        )
        self.tileVisionDot, self.tileVisionVal = self._make_kpi_tile(
            row2, "视觉追踪守卫", "待机"
        )
        self.tileDriverDot, self.tileDriverVal = self._make_kpi_tile(
            row2, "底层驱动上限", "实机 10.0 mm/s"
        )
        self.tileImuDot, self.tileImuVal = self._make_kpi_tile(
            row2, "D455F IMU 航向", "未连接"
        )
        vbox.addLayout(row2)
        return frame

    def _make_kpi_tile(self, parent_layout: QHBoxLayout, title_text: str, init_val: str) -> tuple[QLabel, QLabel]:
        tile = QFrame(self)
        tile.setObjectName("kpiTile")
        tile.setMinimumWidth(0)
        h = QHBoxLayout(tile)
        h.setContentsMargins(8, 4, 8, 4)
        h.setSpacing(6)
        dot = QLabel(tile)
        _set_dot(dot, DOT_GRAY)
        h.addWidget(dot)
        inner = QVBoxLayout()
        inner.setSpacing(1)
        t_lbl = QLabel(title_text, tile)
        t_lbl.setObjectName("kpiTitle")
        v_lbl = QLabel(init_val, tile)
        v_lbl.setObjectName("kpiValue")
        inner.addWidget(t_lbl)
        inner.addWidget(v_lbl)
        h.addLayout(inner, stretch=1)
        parent_layout.addWidget(tile, stretch=1)
        return dot, v_lbl

    def _wrap_scroll_tab(self, content: QWidget) -> QScrollArea:
        sa = QScrollArea(self)
        sa.setWidgetResizable(True)
        sa.setWidget(content)
        return sa

    def _build_left_tabs(self) -> QTabWidget:
        tabs = QTabWidget(self)
        tabs.setUsesScrollButtons(False)
        tabs.addTab(self._wrap_scroll_tab(self._build_calib_tab()), "手动标定 (主)")
        tabs.addTab(self._wrap_scroll_tab(self._build_penetration_tab()), "对位贯入 (4)")
        tabs.addTab(self._wrap_scroll_tab(self._build_manual_audit_tab()), "定距与点动")
        return tabs

    def _build_calib_tab(self) -> QWidget:
        page = QWidget(self)
        layout = QVBoxLayout(page)
        layout.setContentsMargins(6, 6, 6, 6)
        layout.setSpacing(8)

        # Group 1: Full-manual geometric & probe baseline parameters
        g_cfg = QGroupBox("1. 手动标定参数（全部可手工录入）", page)
        gc_l = QGridLayout(g_cfg)
        gc_l.setSpacing(6)

        gc_l.addWidget(QLabel("地面行程 s_ground (mm):", g_cfg), 0, 0)
        self.sGroundSpin = QDoubleSpinBox(g_cfg)
        self.sGroundSpin.setRange(5.0, 400.0)
        self.sGroundSpin.setDecimals(2)
        self.sGroundSpin.setValue(120.0)
        gc_l.addWidget(self.sGroundSpin, 0, 1)

        gc_l.addWidget(QLabel("标定板厚 (mm):", g_cfg), 1, 0)
        self.boardThickSpin = QDoubleSpinBox(g_cfg)
        self.boardThickSpin.setRange(0.0, 20.0)
        self.boardThickSpin.setDecimals(2)
        self.boardThickSpin.setValue(0.0)
        gc_l.addWidget(self.boardThickSpin, 1, 1)

        gc_l.addWidget(QLabel("方格边长 (mm):", g_cfg), 2, 0)
        self.squareSizeSpin = QDoubleSpinBox(g_cfg)
        self.squareSizeSpin.setRange(2.0, 200.0)
        self.squareSizeSpin.setDecimals(2)
        self.squareSizeSpin.setValue(20.0)
        gc_l.addWidget(self.squareSizeSpin, 2, 1)

        gc_l.addWidget(QLabel("基准角点 (行 / 列):", g_cfg), 3, 0)
        ref_rc_row = QHBoxLayout()
        ref_rc_row.setSpacing(4)
        self.refRowSpin = QSpinBox(g_cfg)
        self.refRowSpin.setRange(0, 7)
        self.refRowSpin.setPrefix("行 ")
        self.refRowSpin.setValue(0)
        self.refColSpin = QSpinBox(g_cfg)
        self.refColSpin.setRange(0, 10)
        self.refColSpin.setPrefix("列 ")
        self.refColSpin.setValue(7)
        ref_rc_row.addWidget(self.refRowSpin, stretch=1)
        ref_rc_row.addWidget(self.refColSpin, stretch=1)
        gc_l.addLayout(ref_rc_row, 3, 1)

        gc_l.addWidget(QLabel("基准横偏 Y0 (mm):", g_cfg), 4, 0)
        self.refOffsetYSpin = QDoubleSpinBox(g_cfg)
        self.refOffsetYSpin.setRange(-500.0, 500.0)
        self.refOffsetYSpin.setDecimals(2)
        self.refOffsetYSpin.setValue(0.0)
        self.refOffsetYSpin.setToolTip("第 0 参考线时基准角点相对探头落点 O_V 的横向偏移（车体左侧 +Y_V 为正，右侧为负）")
        gc_l.addWidget(self.refOffsetYSpin, 4, 1)
        layout.addWidget(g_cfg)

        # Group 2: Full-manual stop-by-stop capture + step/cumulative/lateral input + offline solver
        g3_m = QGroupBox("2. 逐站手动采图与移动距离录入（可仅连相机，支持离线重算）", page)
        g3m_l = QVBoxLayout(g3_m)
        g3m_l.setSpacing(6)

        man_note = QLabel(
            "全手动流程：可仅点击顶部“连接相机”并手推/移车到各停靠点，在下方输入本步移动距离（支持步长 Δd 正退负进或累计退距，也可先留空后在表内补充/改填），点击“采集当前站 (10帧)”。采满 >=2 站后直接解算或存 JSON 离线重算。",
            g3_m,
        )
        man_note.setObjectName("strategyNote")
        man_note.setWordWrap(True)
        man_note.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        g3m_l.addWidget(man_note)

        move_row = QHBoxLayout()
        move_row.setSpacing(4)
        move_row.addWidget(QLabel("速度:", g3_m))
        self.manualDriveSpeedSpin = QDoubleSpinBox(g3_m)
        self.manualDriveSpeedSpin.setRange(10.0, 120.0)
        self.manualDriveSpeedSpin.setDecimals(0)
        self.manualDriveSpeedSpin.setSuffix(" mm/s")
        self.manualDriveSpeedSpin.setMaximumWidth(88)
        self.manualDriveSpeedSpin.setValue(35.0)
        self.quickFwdBtn = QPushButton("▲ 前进", g3_m)
        self.quickFwdBtn.setObjectName("chassisDirBtn")
        self.quickFwdBtn.clicked.connect(lambda: self._on_manual_calib_move(+1.0))
        self.quickStopBtn = QPushButton("刹停", g3_m)
        self.quickStopBtn.setObjectName("chassisStopBtn")
        self.quickStopBtn.clicked.connect(self._on_manual_chassis_stop)
        self.quickBwdBtn = QPushButton("▼ 后退", g3_m)
        self.quickBwdBtn.setObjectName("chassisDirBtn")
        self.quickBwdBtn.clicked.connect(lambda: self._on_manual_calib_move(-1.0))
        move_row.addWidget(self.manualDriveSpeedSpin)
        move_row.addWidget(self.quickFwdBtn, stretch=1)
        move_row.addWidget(self.quickStopBtn, stretch=1)
        move_row.addWidget(self.quickBwdBtn, stretch=1)
        g3m_l.addLayout(move_row)

        dist_row = QHBoxLayout()
        dist_row.setSpacing(4)
        self.distEntryModeCombo = QComboBox(g3_m)
        self.distEntryModeCombo.addItems(["步长 Δd (退+/进-)", "累计退距 (mm)"])
        self.distEntryModeCombo.setMinimumWidth(116)
        self.manualDistInputEdit = QLineEdit(g3_m)
        self.manualDistInputEdit.setPlaceholderText("移动距 mm (可留空后填)")
        self.manualLatInputEdit = QLineEdit(g3_m)
        self.manualLatInputEdit.setPlaceholderText("横偏 Δy (0)")
        self.manualLatInputEdit.setMaximumWidth(96)
        self.manualLatInputEdit.setToolTip("本站在 +Y_V (车体左侧为正) 相对基准偏移的横向位移 (mm)，直行留空按 0 处理")
        dist_row.addWidget(self.distEntryModeCombo)
        dist_row.addWidget(self.manualDistInputEdit, stretch=1)
        dist_row.addWidget(self.manualLatInputEdit)
        g3m_l.addLayout(dist_row)

        cap_row = QHBoxLayout()
        cap_row.setSpacing(4)
        self.captureStationBtn = QPushButton("采集当前站 (10帧)", g3_m)
        self.captureStationBtn.setObjectName("primaryActionBtn")
        self.captureStationBtn.clicked.connect(self.on_capture_manual_station_clicked)
        self.deleteStationBtn = QPushButton("删选中站", g3_m)
        self.deleteStationBtn.clicked.connect(self.on_delete_selected_station_clicked)
        self.clearStationsBtn = QPushButton("清空", g3_m)
        self.clearStationsBtn.setMaximumWidth(56)
        self.clearStationsBtn.clicked.connect(self.on_clear_manual_stations_clicked)
        cap_row.addWidget(self.captureStationBtn, stretch=2)
        cap_row.addWidget(self.deleteStationBtn, stretch=1)
        cap_row.addWidget(self.clearStationsBtn)
        g3m_l.addLayout(cap_row)

        self.manualStationsTable = QTableWidget(0, 5, g3_m)
        self.manualStationsTable.setHorizontalHeaderLabels(["站", "角点", "步长Δd", "累计退距", "横偏Δy"])
        self.manualStationsTable.verticalHeader().setVisible(False)
        self.manualStationsTable.verticalHeader().setDefaultSectionSize(26)
        self.manualStationsTable.horizontalHeader().setSectionResizeMode(0, QHeaderView.ResizeToContents)
        self.manualStationsTable.horizontalHeader().setSectionResizeMode(1, QHeaderView.ResizeToContents)
        self.manualStationsTable.horizontalHeader().setSectionResizeMode(2, QHeaderView.Stretch)
        self.manualStationsTable.horizontalHeader().setSectionResizeMode(3, QHeaderView.Stretch)
        self.manualStationsTable.horizontalHeader().setSectionResizeMode(4, QHeaderView.Stretch)
        self.manualStationsTable.setSelectionBehavior(QAbstractItemView.SelectRows)
        self.manualStationsTable.setSelectionMode(QAbstractItemView.SingleSelection)
        self.manualStationsTable.setEditTriggers(
            QAbstractItemView.DoubleClicked
            | QAbstractItemView.EditKeyPressed
            | QAbstractItemView.AnyKeyPressed
        )
        self.manualStationsTable.setAlternatingRowColors(True)
        self.manualStationsTable.setMinimumHeight(112)
        self.manualStationsTable.setMaximumHeight(170)
        self.manualStationsTable.itemChanged.connect(self._on_manual_station_cell_changed)
        g3m_l.addWidget(self.manualStationsTable)

        raw_row = QHBoxLayout()
        raw_row.setSpacing(6)
        self.saveRawStationsBtn = QPushButton("保存原始数据 JSON", g3_m)
        self.saveRawStationsBtn.clicked.connect(self.on_save_raw_stations_clicked)
        self.loadRawStationsBtn = QPushButton("载入原始数据 JSON", g3_m)
        self.loadRawStationsBtn.clicked.connect(self.on_load_raw_stations_clicked)
        raw_row.addWidget(self.saveRawStationsBtn, stretch=1)
        raw_row.addWidget(self.loadRawStationsBtn, stretch=1)
        g3m_l.addLayout(raw_row)

        out_box = QHBoxLayout()
        out_box.setSpacing(4)
        out_box.addWidget(QLabel("输出 YAML:", g3_m))
        self.calibOutEdit = QLineEdit(str(DEFAULT_CALIB_YAML), g3_m)
        self.browseOutBtn = QPushButton("浏览", g3_m)
        self.browseOutBtn.clicked.connect(self._on_browse_calib_save)
        out_box.addWidget(self.calibOutEdit, stretch=1)
        out_box.addWidget(self.browseOutBtn)
        g3m_l.addLayout(out_box)

        self.solveManualBtn = QPushButton("根据实测数据解算外参并保存 YAML", g3_m)
        self.solveManualBtn.setObjectName("primaryActionBtn")
        self.solveManualBtn.clicked.connect(self.on_solve_manual_calib_clicked)
        g3m_l.addWidget(self.solveManualBtn)

        self.manualStageLabel = QLabel(
            "手动站数：0 站（停稳后采集 >=2 站，可随时输入或离线改填距离后解算）",
            g3_m,
        )
        self.manualStageLabel.setWordWrap(True)
        self.manualStageLabel.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        g3m_l.addWidget(self.manualStageLabel)

        self.calibProgressBar = QProgressBar(g3_m)
        self.calibProgressBar.setRange(0, 100)
        self.calibProgressBar.setValue(0)
        g3m_l.addWidget(self.calibProgressBar)

        self.calibStageLabel = QLabel("当前阶段：待命", g3_m)
        self.calibStageLabel.setWordWrap(True)
        self.calibStageLabel.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        g3m_l.addWidget(self.calibStageLabel)

        layout.addWidget(g3_m)

        # Group 3: Optional Z-axis Touch-off & Board Hover Helpers (only needed if Z-axis is connected)
        g1 = QGroupBox("3. Z 轴点动对刀与 GP290 贴板悬停辅助 (选配，需连 Z 轴)", page)
        g1_l = QGridLayout(g1)
        g1_l.setSpacing(6)

        self.homeTopBtn = QPushButton("▲ 回顶零点 (0.0 mm)", g1)
        self.homeTopBtn.clicked.connect(self.on_home_top_clicked)
        g1_l.addWidget(self.homeTopBtn, 0, 0, 1, 2)

        preset_row = QHBoxLayout()
        preset_row.setSpacing(3)
        preset_row.addWidget(QLabel("步长预设:", g1))
        for val in (0.5, 2.0, 5.0, 10.0):
            b = QPushButton(f"{val:g}", g1)
            b.setMinimumWidth(34)
            b.setMaximumWidth(48)
            b.clicked.connect(lambda _chk=False, v=val: self.jogStepSpin.setValue(v))
            preset_row.addWidget(b)
        g1_l.addLayout(preset_row, 1, 0, 1, 2)

        g1_l.addWidget(QLabel("点动步长 (mm):", g1), 2, 0)
        self.jogStepSpin = QDoubleSpinBox(g1)
        self.jogStepSpin.setRange(0.1, 50.0)
        self.jogStepSpin.setSingleStep(0.5)
        self.jogStepSpin.setValue(0.5)
        g1_l.addWidget(self.jogStepSpin, 2, 1)

        g1_l.addWidget(QLabel("点动速度 (mm/s):", g1), 3, 0)
        self.jogSpeedSpin = QDoubleSpinBox(g1)
        self.jogSpeedSpin.setRange(0.2, 10.0)
        self.jogSpeedSpin.setSingleStep(0.5)
        self.jogSpeedSpin.setValue(3.0)
        g1_l.addWidget(self.jogSpeedSpin, 3, 1)

        self.jogDownBtn = QPushButton("▼ 下行 (+step)", g1)
        self.jogDownBtn.clicked.connect(lambda: self.on_jog_clicked(+1.0))
        self.jogUpBtn = QPushButton("▲ 上行 (-step)", g1)
        self.jogUpBtn.clicked.connect(lambda: self.on_jog_clicked(-1.0))
        g1_l.addWidget(self.jogDownBtn, 4, 0)
        g1_l.addWidget(self.jogUpBtn, 4, 1)

        self.confirmGroundBtn = QPushButton("确认触地 → 写入上方 s_ground_mm", g1)
        self.confirmGroundBtn.clicked.connect(self.on_confirm_ground_clicked)
        g1_l.addWidget(self.confirmGroundBtn, 5, 0, 1, 2)

        g1_l.addWidget(QLabel("悬停/回顶速度 (mm/s):", g1), 6, 0)
        self.boardHoverSpeedSpin = QDoubleSpinBox(g1)
        self.boardHoverSpeedSpin.setRange(0.2, 10.0)
        self.boardHoverSpeedSpin.setDecimals(1)
        self.boardHoverSpeedSpin.setSingleStep(0.5)
        self.boardHoverSpeedSpin.setValue(2.0)
        g1_l.addWidget(self.boardHoverSpeedSpin, 6, 1)

        self.boardHoverBtn = QPushButton("▼ 悬停 s_ground-1.5", g1)
        self.boardHoverBtn.clicked.connect(self.on_board_hover_clicked)
        self.boardRetractBtn = QPushButton("贴板完成 → 回顶 0.0", g1)
        self.boardRetractBtn.clicked.connect(self.on_board_retract_clicked)
        g1_l.addWidget(self.boardHoverBtn, 7, 0)
        g1_l.addWidget(self.boardRetractBtn, 7, 1)
        layout.addWidget(g1)

        # Group 4: Legacy Function 3 Auto 3-stop reverse sampling
        g3 = QGroupBox("4. 自动 3 站倒车标定 (备选，需连底盘与相机)", page)
        g3_l = QGridLayout(g3)
        g3_l.setSpacing(6)

        g3_l.addWidget(QLabel("1/2/3站(mm):", g3), 0, 0)
        step_box = QHBoxLayout()
        step_box.setSpacing(3)
        self.step1Spin = QDoubleSpinBox(g3)
        self.step1Spin.setRange(-800.0, -20.0)
        self.step1Spin.setDecimals(0)
        self.step1Spin.setMaximumWidth(64)
        self.step1Spin.setValue(-250.0)
        self.step2Spin = QDoubleSpinBox(g3)
        self.step2Spin.setRange(-500.0, -20.0)
        self.step2Spin.setDecimals(0)
        self.step2Spin.setMaximumWidth(64)
        self.step2Spin.setValue(-140.0)
        self.step3Spin = QDoubleSpinBox(g3)
        self.step3Spin.setRange(-500.0, -20.0)
        self.step3Spin.setDecimals(0)
        self.step3Spin.setMaximumWidth(64)
        self.step3Spin.setValue(-140.0)
        step_box.addWidget(self.step1Spin)
        step_box.addWidget(self.step2Spin)
        step_box.addWidget(self.step3Spin)
        g3_l.addLayout(step_box, 0, 1)

        g3_l.addWidget(QLabel("退速 / 静置:", g3), 1, 0)
        spd_box = QHBoxLayout()
        spd_box.setSpacing(4)
        self.revSpeedSpin = QDoubleSpinBox(g3)
        self.revSpeedSpin.setRange(5.0, 90.0)
        self.revSpeedSpin.setMaximumWidth(95)
        self.revSpeedSpin.setValue(35.0)
        self.settleSpin = QDoubleSpinBox(g3)
        self.settleSpin.setRange(0.0, 10.0)
        self.settleSpin.setMaximumWidth(95)
        self.settleSpin.setValue(1.0)
        spd_box.addWidget(self.revSpeedSpin)
        spd_box.addWidget(self.settleSpin)
        g3_l.addLayout(spd_box, 1, 1)

        self.askRulerCheck = QCheckBox("第 1 站弹窗输入钢直尺实测 d1_mm", g3)
        self.askRulerCheck.setChecked(True)
        g3_l.addWidget(self.askRulerCheck, 2, 0, 1, 2)

        imu_row = QHBoxLayout()
        imu_row.setSpacing(6)
        self.imuHoldCheck = QCheckBox("启用 IMU 航向防偏 (默认关)", g3)
        self.imuHoldCheck.setChecked(False)
        self.imuHoldCheck.toggled.connect(self._on_imu_settings_changed)
        self.imuSignCombo = QComboBox(g3)
        self.imuSignCombo.addItems(["符号 +1", "符号 -1"])
        self.imuSignCombo.setMaximumWidth(86)
        self.imuSignCombo.currentIndexChanged.connect(self._on_imu_settings_changed)
        self.imuCalibBtn = QPushButton("静止校零", g3)
        self.imuCalibBtn.setMaximumWidth(78)
        self.imuCalibBtn.clicked.connect(self.on_imu_calibrate_clicked)
        imu_row.addWidget(self.imuHoldCheck, stretch=1)
        imu_row.addWidget(self.imuSignCombo)
        imu_row.addWidget(self.imuCalibBtn)
        g3_l.addLayout(imu_row, 3, 0, 1, 2)

        self.startCalibBtn = QPushButton("开始 3 站自动倒车标定并保存", g3)
        self.startCalibBtn.setObjectName("primaryActionBtn")
        self.startCalibBtn.clicked.connect(self.on_start_auto_calib_clicked)
        g3_l.addWidget(self.startCalibBtn, 4, 0, 1, 2)

        layout.addWidget(g3)
        layout.addStretch(1)
        return page

    def _build_penetration_tab(self) -> QWidget:
        page = QWidget(self)
        layout = QVBoxLayout(page)
        layout.setContentsMargins(6, 6, 6, 6)
        layout.setSpacing(8)

        # Group 1: Calibration YAML
        g1 = QGroupBox("1. 加载标定外参 (calib_mount_a.yaml)", page)
        g1_l = QGridLayout(g1)
        g1_l.setSpacing(6)
        path_row = QHBoxLayout()
        self.calibLoadEdit = QLineEdit(str(DEFAULT_CALIB_YAML), g1)
        self.browseLoadBtn = QPushButton("浏览", g1)
        self.browseLoadBtn.clicked.connect(self._on_browse_calib_load)
        self.loadCalibBtn = QPushButton("加载", g1)
        self.loadCalibBtn.clicked.connect(self.on_load_calib_clicked)
        path_row.addWidget(self.calibLoadEdit, stretch=1)
        path_row.addWidget(self.browseLoadBtn)
        path_row.addWidget(self.loadCalibBtn)
        g1_l.addLayout(path_row, 0, 0, 1, 2)

        self.calibSummaryLabel = QLabel("尚未加载外参 YAML（完成左侧标定将自动载入）", g1)
        self.calibSummaryLabel.setWordWrap(True)
        self.calibSummaryLabel.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        g1_l.addWidget(self.calibSummaryLabel, 1, 0, 1, 2)
        layout.addWidget(g1)

        # Group 2: 4-step board recognition, target pick, 3D XYZ -> chassis X positioning (no Z motion)
        g_tx = QGroupBox("2. 标定板选点与底盘纵向定位（4 步流程，仅行进方向，不动 Z 轴）", page)
        gtx_l = QVBoxLayout(g_tx)
        gtx_l.setSpacing(5)

        # Step 1: Recognize calibration board in camera view
        step1_row = QHBoxLayout()
        step1_row.setSpacing(4)
        self.detectBoardBtn = QPushButton("1. 识别标定板", g_tx)
        self.detectBoardBtn.clicked.connect(self.on_detect_board_clicked)
        self.showCornerIdxCheck = QCheckBox("显示行列号", g_tx)
        self.showCornerIdxCheck.setChecked(True)
        self.showCornerIdxCheck.toggled.connect(self._on_corner_idx_toggled)
        step1_row.addWidget(self.detectBoardBtn, stretch=1)
        step1_row.addWidget(self.showCornerIdxCheck)
        gtx_l.addLayout(step1_row)

        self.boardDetectStatusLbl = QLabel(
            "步骤1：未识别（请连接相机并确保 GP290 标定板位于视野内）", g_tx
        )
        self.boardDetectStatusLbl.setWordWrap(True)
        self.boardDetectStatusLbl.setMinimumHeight(34)
        self.boardDetectStatusLbl.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        gtx_l.addWidget(self.boardDetectStatusLbl)

        # Step 2: Select target position on the calibration board
        snap_row = QHBoxLayout()
        snap_row.setSpacing(4)
        self.targetSnapCornerCheck = QCheckBox("点击画面自动吸附最近角点", g_tx)
        self.targetSnapCornerCheck.setChecked(True)
        self.clearTargetBtn = QPushButton("清除选点", g_tx)
        self.clearTargetBtn.setMaximumWidth(74)
        self.clearTargetBtn.clicked.connect(self.on_clear_target_clicked)
        snap_row.addWidget(self.targetSnapCornerCheck, stretch=1)
        snap_row.addWidget(self.clearTargetBtn)
        gtx_l.addLayout(snap_row)

        rc_row = QHBoxLayout()
        rc_row.setSpacing(4)
        rc_row.addWidget(QLabel("角点:", g_tx))
        self.targetRowSpin = QSpinBox(g_tx)
        self.targetRowSpin.setRange(0, 7)
        self.targetRowSpin.setPrefix("行 ")
        self.targetRowSpin.setMaximumWidth(70)
        self.targetRowSpin.setValue(0)
        self.targetColSpin = QSpinBox(g_tx)
        self.targetColSpin.setRange(0, 10)
        self.targetColSpin.setPrefix("列 ")
        self.targetColSpin.setMaximumWidth(70)
        self.targetColSpin.setValue(7)
        self.pickCornerTargetBtn = QPushButton("2. 选中该角点", g_tx)
        self.pickCornerTargetBtn.clicked.connect(self.on_pick_corner_target_clicked)
        rc_row.addWidget(self.targetRowSpin)
        rc_row.addWidget(self.targetColSpin)
        rc_row.addWidget(self.pickCornerTargetBtn, stretch=1)
        gtx_l.addLayout(rc_row)

        self.selectedTargetInfoLbl = QLabel(
            "步骤2 当前选点：未选点（请在右侧图像点击标定板或点击“2. 选中该角点”）", g_tx
        )
        self.selectedTargetInfoLbl.setWordWrap(True)
        self.selectedTargetInfoLbl.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        gtx_l.addWidget(self.selectedTargetInfoLbl)

        # Step 3: Compute 3D XYZ displacement and convert to chassis longitudinal displacement
        xyz_row = QHBoxLayout()
        xyz_row.setSpacing(4)
        xyz_row.addWidget(QLabel("算法:", g_tx))
        self.targetXyzSourceCombo = QComboBox(g_tx)
        self.targetXyzSourceCombo.setSizeAdjustPolicy(
            QComboBox.AdjustToMinimumContentsLengthWithIcon
        )
        self.targetXyzSourceCombo.setMinimumContentsLength(10)
        self.targetXyzSourceCombo.addItems(["射线交板面 (推荐)", "RGB-D 深度直算"])
        self.targetXyzSourceCombo.currentIndexChanged.connect(self._on_xyz_source_changed)
        self.calcTargetXyzBtn = QPushButton("3. 计算 XYZ 与位移", g_tx)
        self.calcTargetXyzBtn.clicked.connect(self.on_compute_target_xyz_clicked)
        xyz_row.addWidget(self.targetXyzSourceCombo, stretch=1)
        xyz_row.addWidget(self.calcTargetXyzBtn)
        gtx_l.addLayout(xyz_row)

        self.targetXyzResultLbl = QLabel(
            "步骤3：待解算（选中目标并加载外参 YAML 后自动/手动计算相机系与探头系 XYZ 及底盘纵向位移）",
            g_tx,
        )
        self.targetXyzResultLbl.setObjectName("strategyNote")
        self.targetXyzResultLbl.setWordWrap(True)
        self.targetXyzResultLbl.setMinimumHeight(64)
        self.targetXyzResultLbl.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        gtx_l.addWidget(self.targetXyzResultLbl)

        # Step 4: Send longitudinal displacement command & move chassis
        dx_row = QHBoxLayout()
        dx_row.setSpacing(4)
        dx_row.addWidget(QLabel("前移 dx:", g_tx))
        self.targetMoveDxSpin = QDoubleSpinBox(g_tx)
        self.targetMoveDxSpin.setRange(-5000.0, 5000.0)
        self.targetMoveDxSpin.setDecimals(1)
        self.targetMoveDxSpin.setSuffix(" mm")
        self.targetMoveDxSpin.setValue(0.0)
        dx_row.addWidget(self.targetMoveDxSpin, stretch=1)
        dx_row.addWidget(QLabel("速度:", g_tx))
        self.targetMoveSpeedSpin = QDoubleSpinBox(g_tx)
        self.targetMoveSpeedSpin.setRange(1.0, 100.0)
        self.targetMoveSpeedSpin.setDecimals(1)
        self.targetMoveSpeedSpin.setSuffix(" mm/s")
        self.targetMoveSpeedSpin.setMaximumWidth(92)
        self.targetMoveSpeedSpin.setValue(25.0)
        self.targetMoveSpeedSpin.valueChanged.connect(self._on_target_speed_changed)
        dx_row.addWidget(self.targetMoveSpeedSpin)
        gtx_l.addLayout(dx_row)

        mode_row = QHBoxLayout()
        mode_row.setSpacing(4)
        mode_row.addWidget(QLabel("方式:", g_tx))
        self.targetMoveModeCombo = QComboBox(g_tx)
        self.targetMoveModeCombo.setSizeAdjustPolicy(QComboBox.AdjustToMinimumContentsLengthWithIcon)
        self.targetMoveModeCombo.addItems(
            ["单次定距前移 (仅 X 向)", "视觉X闭环+盲区定距 (角点)"]
        )
        mode_row.addWidget(self.targetMoveModeCombo, stretch=1)
        gtx_l.addLayout(mode_row)

        cal_row = QHBoxLayout()
        cal_row.setSpacing(4)
        cal_row.addWidget(QLabel("方向:", g_tx))
        self.chassisDirModeCombo = QComboBox(g_tx)
        self.chassisDirModeCombo.setSizeAdjustPolicy(QComboBox.AdjustToMinimumContentsLengthWithIcon)
        self.chassisDirModeCombo.addItems(
            ["标准 (+Vx 朝板)", "车头反向 (-Vx 朝板)", "仅里程反号 (+Vx 朝板)"]
        )
        self.chassisDirModeCombo.setToolTip(
            "若实车“前进”远离标定板且里程为负，选“车头反向”；若“前进”朝板但里程读数反号，选“仅里程反号”。"
        )
        self.chassisDirModeCombo.currentIndexChanged.connect(self._on_chassis_cal_settings_changed)
        cal_row.addWidget(self.chassisDirModeCombo, stretch=1)
        cal_row.addWidget(QLabel("比例:", g_tx))
        self.chassisDistScaleSpin = QDoubleSpinBox(g_tx)
        self.chassisDistScaleSpin.setRange(0.500, 2.000)
        self.chassisDistScaleSpin.setDecimals(3)
        self.chassisDistScaleSpin.setSingleStep(0.01)
        self.chassisDistScaleSpin.setMaximumWidth(78)
        self.chassisDistScaleSpin.setValue(1.000)
        self.chassisDistScaleSpin.setToolTip("真实位移 / 原始里程计换算比例（默认 1.000）")
        self.chassisDistScaleSpin.valueChanged.connect(self._on_chassis_cal_settings_changed)
        cal_row.addWidget(self.chassisDistScaleSpin)
        gtx_l.addLayout(cal_row)

        act_row = QHBoxLayout()
        act_row.setSpacing(4)
        self.moveToTargetXBtn = QPushButton("4. 下发底盘位移指令并移动 (仅 X 向)", g_tx)
        self.moveToTargetXBtn.setObjectName("primaryActionBtn")
        self.moveToTargetXBtn.clicked.connect(self.on_move_to_target_x_clicked)
        self.targetMoveStopBtn = QPushButton("■ 刹停", g_tx)
        self.targetMoveStopBtn.setObjectName("chassisStopBtn")
        self.targetMoveStopBtn.setMaximumWidth(76)
        self.targetMoveStopBtn.clicked.connect(self._on_stop_target_x_move)
        act_row.addWidget(self.moveToTargetXBtn, stretch=1)
        act_row.addWidget(self.targetMoveStopBtn)
        gtx_l.addLayout(act_row)

        self.targetMoveProgressBar = QProgressBar(g_tx)
        self.targetMoveProgressBar.setRange(0, 100)
        self.targetMoveProgressBar.setValue(0)
        gtx_l.addWidget(self.targetMoveProgressBar)

        self.targetMoveStatusLbl = QLabel("步骤4：待命（仅控制底盘前后位移，不动 Z 轴）", g_tx)
        self.targetMoveStatusLbl.setWordWrap(True)
        self.targetMoveStatusLbl.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        gtx_l.addWidget(self.targetMoveStatusLbl)

        layout.addWidget(g_tx)

        # Group 3: Mode & Target Depth
        g2 = QGroupBox("3. 全自动贯入模式与目标贯入深度 (可选，需连 Z 轴)", page)
        g2_l = QGridLayout(g2)
        g2_l.setSpacing(6)

        g2_l.addWidget(QLabel("试验模式:", g2), 0, 0)
        self.penModeCombo = QComboBox(g2)
        self.penModeCombo.setSizeAdjustPolicy(QComboBox.AdjustToMinimumContentsLengthWithIcon)
        self.penModeCombo.addItems(
            ["verify · 验证 (离地悬停测误差)", "work · 作业 (实土贯入+回调)"]
        )
        self.penModeCombo.currentIndexChanged.connect(self._on_pen_mode_changed)
        g2_l.addWidget(self.penModeCombo, 0, 1)

        g2_l.addWidget(QLabel("target_depth_mm (相对地面):", g2), 1, 0)
        self.targetDepthSpin = QDoubleSpinBox(g2)
        self.targetDepthSpin.setRange(-50.0, -0.5)
        self.targetDepthSpin.setDecimals(2)
        self.targetDepthSpin.setValue(-2.0)
        g2_l.addWidget(self.targetDepthSpin, 1, 1)

        strat = QLabel(
            "策略：dx>120mm 70mm/s 优先纠偏 | <=120mm 20mm/s 蠕行 | "
            "盲区失锁转里程计定距 | 异物拦截 ±10mm | 到位<=3mm 冻结视觉两段贯入 (40→15→回顶35 mm/s)",
            g2,
        )
        strat.setObjectName("strategyNote")
        strat.setWordWrap(True)
        strat.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        g2_l.addWidget(strat, 2, 0, 1, 2)
        layout.addWidget(g2)

        # Group 4: Online execution + live readouts
        g3 = QGroupBox("4. 闭环对位与两段速悬停/贯入执行", page)
        g3_l = QGridLayout(g3)
        g3_l.setSpacing(6)

        self.startPenBtn = QPushButton("开始视觉引导自动对位贯入", g3)
        self.startPenBtn.setObjectName("primaryActionBtn")
        self.startPenBtn.clicked.connect(self.on_start_visual_pen_clicked)
        g3_l.addWidget(self.startPenBtn, 0, 0, 1, 2)

        self.confirmHoverRetractBtn = QPushButton("确认塞尺测完 → 回顶 0.0 mm 并解锁", g3)
        self.confirmHoverRetractBtn.setObjectName("confirmHoverRetractBtn")
        self.confirmHoverRetractBtn.setProperty("awaiting", "false")
        self.confirmHoverRetractBtn.setEnabled(False)
        self.confirmHoverRetractBtn.clicked.connect(self.on_confirm_hover_retract_clicked)
        g3_l.addWidget(self.confirmHoverRetractBtn, 1, 0, 1, 2)

        self.vpStageLbl = QLabel("当前阶段：待命", g3)
        self.vpDxDyLbl = QLabel("目标偏差：dx = -- mm , dy = -- mm , 径向 = -- mm", g3)
        self.vpZDevLbl = QLabel("平面/异物监测：Z_V = -- mm (阈值 ±10.0 mm)", g3)
        self.vpLatchLbl = QLabel("锁存与速度：未锁存 · 控制律 = --", g3)
        for lbl in (self.vpStageLbl, self.vpDxDyLbl, self.vpZDevLbl, self.vpLatchLbl):
            lbl.setWordWrap(True)
            lbl.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        g3_l.addWidget(self.vpStageLbl, 2, 0, 1, 2)
        g3_l.addWidget(self.vpDxDyLbl, 3, 0, 1, 2)
        g3_l.addWidget(self.vpZDevLbl, 4, 0, 1, 2)
        g3_l.addWidget(self.vpLatchLbl, 5, 0, 1, 2)

        layout.addWidget(g3)
        layout.addStretch(1)
        return page

    def _build_manual_audit_tab(self) -> QWidget:
        page = QWidget(self)
        layout = QVBoxLayout(page)
        layout.setContentsMargins(6, 6, 6, 6)
        layout.setSpacing(8)

        # Group 1: Dedicated Speed (mm/s) + Total Displacement (mm) linear controller
        g_dist = QGroupBox("1. 底盘定速定距控制（速度 mm/s + 总位移 mm，纯直线）", page)
        gd_l = QVBoxLayout(g_dist)
        gd_l.setSpacing(5)

        self._manual_dist_preset_btns: list[QPushButton] = []

        spd_row = QHBoxLayout()
        spd_row.setSpacing(4)
        spd_row.addWidget(QLabel("前进速度:", g_dist))
        self.manFwdSpeedSpin = QDoubleSpinBox(g_dist)
        self.manFwdSpeedSpin.setRange(1.0, 100.0)
        self.manFwdSpeedSpin.setDecimals(1)
        self.manFwdSpeedSpin.setSingleStep(5.0)
        self.manFwdSpeedSpin.setSuffix(" mm/s")
        self.manFwdSpeedSpin.setMaximumWidth(98)
        self.manFwdSpeedSpin.setValue(35.0)
        self.manFwdSpeedSpin.valueChanged.connect(self._update_manual_dist_preview)
        spd_row.addWidget(self.manFwdSpeedSpin, stretch=1)

        spd_row.addWidget(QLabel("后退速度:", g_dist))
        self.manBwdSpeedSpin = QDoubleSpinBox(g_dist)
        self.manBwdSpeedSpin.setRange(1.0, 100.0)
        self.manBwdSpeedSpin.setDecimals(1)
        self.manBwdSpeedSpin.setSingleStep(5.0)
        self.manBwdSpeedSpin.setSuffix(" mm/s")
        self.manBwdSpeedSpin.setMaximumWidth(98)
        self.manBwdSpeedSpin.setValue(35.0)
        self.manBwdSpeedSpin.valueChanged.connect(self._update_manual_dist_preview)
        spd_row.addWidget(self.manBwdSpeedSpin, stretch=1)
        gd_l.addLayout(spd_row)

        spd_pre_row = QHBoxLayout()
        spd_pre_row.setSpacing(3)
        spd_pre_row.addWidget(QLabel("速度预设:", g_dist))
        for sv in (10.0, 20.0, 35.0, 50.0, 80.0, 100.0):
            b = QPushButton(f"{sv:g}", g_dist)
            b.setMinimumWidth(28)
            b.setMaximumWidth(44)
            b.clicked.connect(lambda _chk=False, v=sv: self._on_speed_preset_clicked(v))
            self._manual_dist_preset_btns.append(b)
            spd_pre_row.addWidget(b)
        gd_l.addLayout(spd_pre_row)

        tot_row = QHBoxLayout()
        tot_row.setSpacing(4)
        tot_row.addWidget(QLabel("总位移 (mm):", g_dist))
        self.manDistSpin = QDoubleSpinBox(g_dist)
        self.manDistSpin.setRange(1.0, 5000.0)
        self.manDistSpin.setDecimals(1)
        self.manDistSpin.setSingleStep(10.0)
        self.manDistSpin.setSuffix(" mm")
        self.manDistSpin.setValue(100.0)
        self.manDistSpin.valueChanged.connect(self._update_manual_dist_preview)
        tot_row.addWidget(self.manDistSpin, stretch=1)
        gd_l.addLayout(tot_row)

        dist_pre_row = QHBoxLayout()
        dist_pre_row.setSpacing(3)
        dist_pre_row.addWidget(QLabel("位移预设:", g_dist))
        for dv in (20.0, 50.0, 100.0, 200.0, 500.0):
            b = QPushButton(f"{dv:g}", g_dist)
            b.setMinimumWidth(32)
            b.setMaximumWidth(52)
            b.clicked.connect(lambda _chk=False, v=dv: self.manDistSpin.setValue(v))
            self._manual_dist_preset_btns.append(b)
            dist_pre_row.addWidget(b)
        gd_l.addLayout(dist_pre_row)

        dist_btn_row = QHBoxLayout()
        dist_btn_row.setSpacing(6)
        self.manMoveFwdDistBtn = QPushButton("▲ 定速前进 (+mm)", g_dist)
        self.manMoveFwdDistBtn.setObjectName("primaryActionBtn")
        self.manMoveFwdDistBtn.clicked.connect(lambda: self._on_manual_chassis_distance(+1.0))
        self.manMoveBwdDistBtn = QPushButton("▼ 定速后退 (-mm)", g_dist)
        self.manMoveBwdDistBtn.setObjectName("chassisDirBtn")
        self.manMoveBwdDistBtn.clicked.connect(lambda: self._on_manual_chassis_distance(-1.0))
        dist_btn_row.addWidget(self.manMoveFwdDistBtn, stretch=1)
        dist_btn_row.addWidget(self.manMoveBwdDistBtn, stretch=1)
        gd_l.addLayout(dist_btn_row)

        aux_row = QHBoxLayout()
        aux_row.setSpacing(4)
        self.manDistStopBtn = QPushButton("■ 刹停", g_dist)
        self.manDistStopBtn.setObjectName("chassisStopBtn")
        self.manDistStopBtn.clicked.connect(self._on_stop_chassis_dist_move)
        self.manReturnZeroBtn = QPushButton("回原点 (X→0)", g_dist)
        self.manReturnZeroBtn.clicked.connect(self._on_return_chassis_zero_clicked)
        self.manZeroOdomBtn = QPushButton("里程计清零", g_dist)
        self.manZeroOdomBtn.clicked.connect(self._on_zero_odom_clicked)
        aux_row.addWidget(self.manDistStopBtn, stretch=1)
        aux_row.addWidget(self.manReturnZeroBtn, stretch=1)
        aux_row.addWidget(self.manZeroOdomBtn, stretch=1)
        gd_l.addLayout(aux_row)

        self.manDistProgressBar = QProgressBar(g_dist)
        self.manDistProgressBar.setRange(0, 100)
        self.manDistProgressBar.setValue(0)
        gd_l.addWidget(self.manDistProgressBar)

        self.manDistStatusLbl = QLabel("定距就绪", g_dist)
        self.manDistStatusLbl.setWordWrap(True)
        self.manDistStatusLbl.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        gd_l.addWidget(self.manDistStatusLbl)
        self._update_manual_dist_preview()
        layout.addWidget(g_dist)

        # Group 2: Jog controls (keeping manVxSpin backward-compatible)
        g1 = QGroupBox("2. 底盘点动控制 (互锁开关在下方控制)", page)
        g1_l = QGridLayout(g1)
        g1_l.setSpacing(6)
        g1_l.addWidget(QLabel("点动速度 (mm/s):", g1), 0, 0)
        self.manVxSpin = QDoubleSpinBox(g1)
        self.manVxSpin.setRange(1.0, 100.0)
        self.manVxSpin.setDecimals(1)
        self.manVxSpin.setValue(35.0)
        self.manVxSpin.valueChanged.connect(self._on_man_vx_changed)
        g1_l.addWidget(self.manVxSpin, 0, 1)

        g1_l.addWidget(QLabel("角速度 (rad/s):", g1), 1, 0)
        self.manWzSpin = QDoubleSpinBox(g1)
        self.manWzSpin.setRange(0.01, 0.10)
        self.manWzSpin.setSingleStep(0.01)
        self.manWzSpin.setValue(0.05)
        g1_l.addWidget(self.manWzSpin, 1, 1)

        self.manFwdBtn = QPushButton("▲ 点动前进", g1)
        self.manFwdBtn.setObjectName("chassisDirBtn")
        self.manFwdBtn.clicked.connect(lambda: self._on_manual_chassis(+1.0, 0.0))
        self.manBwdBtn = QPushButton("▼ 点动后退", g1)
        self.manBwdBtn.setObjectName("chassisDirBtn")
        self.manBwdBtn.clicked.connect(lambda: self._on_manual_chassis(-1.0, 0.0))
        self.manLeftBtn = QPushButton("左转 (+wz)", g1)
        self.manLeftBtn.setObjectName("chassisDirBtn")
        self.manLeftBtn.clicked.connect(lambda: self._on_manual_chassis(0.0, +1.0))
        self.manRightBtn = QPushButton("右转 (-wz)", g1)
        self.manRightBtn.setObjectName("chassisDirBtn")
        self.manRightBtn.clicked.connect(lambda: self._on_manual_chassis(0.0, -1.0))
        self.manStopBtn = QPushButton("■ 刹停锁定", g1)
        self.manStopBtn.setObjectName("chassisStopBtn")
        self.manStopBtn.clicked.connect(self._on_manual_chassis_stop)

        g1_l.addWidget(self.manFwdBtn, 2, 0, 1, 2)
        dir_row = QHBoxLayout()
        dir_row.addWidget(self.manLeftBtn)
        dir_row.addWidget(self.manStopBtn)
        dir_row.addWidget(self.manRightBtn)
        g1_l.addLayout(dir_row, 3, 0, 1, 2)
        g1_l.addWidget(self.manBwdBtn, 4, 0, 1, 2)

        self.imuSignHintLbl = QLabel(
            "IMU 方向核验：点一次“左转 (+wz)”，顶栏 IMU Δψ 应正向增加；若需启用 IMU 闭环请到标定页勾选。",
            g1,
        )
        self.imuSignHintLbl.setObjectName("strategyNote")
        self.imuSignHintLbl.setWordWrap(True)
        self.imuSignHintLbl.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Preferred)
        g1_l.addWidget(self.imuSignHintLbl, 5, 0, 1, 2)
        layout.addWidget(g1)

        g2 = QGroupBox("3. 安全互锁与驱动限幅审计记录", page)
        g2_l = QVBoxLayout(g2)
        g2_l.setSpacing(6)
        self.interlockCheck = QCheckBox(
            "启用双向安全互锁（默认关闭，开启后限制底盘/Z 轴联动）",
            g2,
        )
        self.interlockCheck.setChecked(False)
        self.interlockCheck.toggled.connect(self._on_interlock_toggled)
        g2_l.addWidget(self.interlockCheck)

        lim_row = QHBoxLayout()
        lim_row.setSpacing(4)
        lim_row.addWidget(QLabel("Z 轴限位模式:", g2))
        self.limitModeCombo = QComboBox(g2)
        self.limitModeCombo.setMinimumWidth(96)
        self.limitModeCombo.addItems(["auto", "encoder_and_di", "encoder_zero_only", "modbus_di"])
        lim_row.addWidget(self.limitModeCombo, stretch=1)
        lim_row.addWidget(QLabel("DI:", g2))
        self.limitRegEdit = QLineEdit("0x0009", g2)
        self.limitRegEdit.setMinimumWidth(62)
        self.limitRegEdit.setMaximumWidth(68)
        lim_row.addWidget(self.limitRegEdit)
        g2_l.addLayout(lim_row)
        self.auditTable = QTableWidget(0, 3, g2)
        self.auditTable.setHorizontalHeaderLabels(["时间戳 (s)", "事件类型", "详情"])
        self.auditTable.horizontalHeader().setSectionResizeMode(0, QHeaderView.ResizeToContents)
        self.auditTable.horizontalHeader().setSectionResizeMode(1, QHeaderView.ResizeToContents)
        self.auditTable.horizontalHeader().setSectionResizeMode(2, QHeaderView.Stretch)
        self.auditTable.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self.auditTable.setAlternatingRowColors(True)
        self.auditTable.setMinimumHeight(200)
        g2_l.addWidget(self.auditTable)

        self.refreshAuditBtn = QPushButton("刷新审计记录", g2)
        self.refreshAuditBtn.clicked.connect(self.refresh_audit_table)
        g2_l.addWidget(self.refreshAuditBtn)
        layout.addWidget(g2, stretch=1)
        return page

    def _build_vision_group(self) -> QGroupBox:
        grp = QGroupBox("实时对齐 RGB-D 视野与 GP290 11×8 角点识别叠加", self)
        grp.setObjectName("visionGroup")
        v = QVBoxLayout(grp)
        v.setContentsMargins(8, 8, 8, 8)
        v.setSpacing(6)

        bar = QHBoxLayout()
        bar.setSpacing(8)
        self.overlayCheck = QCheckBox("棋盘格 11×8 / C7 实时叠加", grp)
        self.overlayCheck.setChecked(True)
        bar.addWidget(self.overlayCheck)

        bar.addWidget(QLabel("显示流:", grp))
        self.viewModeCombo = QComboBox(grp)
        self.viewModeCombo.addItems(["彩色对齐 + 特征叠加", "对齐深度伪彩图 (150~2000 mm)"])
        bar.addWidget(self.viewModeCombo)

        self.visionInfoLabel = QLabel("未连接相机", grp)
        bar.addWidget(self.visionInfoLabel, stretch=1)
        v.addLayout(bar)

        self.videoCanvas = VideoCanvasLabel("点击顶部“连接相机”后显示对齐 RGB-D 实时画面", grp)
        self.videoCanvas.clicked_image_uv.connect(self._on_canvas_clicked)
        v.addWidget(self.videoCanvas, stretch=1)
        return grp

    def _build_results_tabs(self) -> QTabWidget:
        tabs = QTabWidget(self)

        # Sub-tab 1: Calibration results & residual diagnostics
        diag_page = QWidget(tabs)
        dl = QVBoxLayout(diag_page)
        dl.setContentsMargins(8, 6, 8, 6)
        dl.setSpacing(6)

        self.yawWarnBanner = QLabel("", diag_page)
        self.yawWarnBanner.setObjectName("yawWarnBanner")
        self.yawWarnBanner.setVisible(False)
        self.yawWarnBanner.setWordWrap(True)
        dl.addWidget(self.yawWarnBanner)

        self.calibMetricsLabel = QLabel(
            "标定外参：尚无解算结果（完成 3 站标定或加载 calib_mount_a.yaml 后显示）", diag_page
        )
        self.calibMetricsLabel.setWordWrap(True)
        dl.addWidget(self.calibMetricsLabel)

        split = QHBoxLayout()
        self.tMatrixText = QPlainTextEdit(diag_page)
        self.tMatrixText.setReadOnly(True)
        self.tMatrixText.setFont(QFont("Consolas", 9))
        self.tMatrixText.setMinimumWidth(270)
        self.tMatrixText.setMaximumWidth(330)
        self.tMatrixText.setPlaceholderText("4×4 T_C2V 变换矩阵...")
        split.addWidget(self.tMatrixText)

        self.stationTable = QTableWidget(0, 8, diag_page)
        self.stationTable.setHorizontalHeaderLabels(
            ["站", "里程", "校准", "角点", "首行", "首列", "RMS", "Max"]
        )
        self.stationTable.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.stationTable.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self.stationTable.setAlternatingRowColors(True)
        split.addWidget(self.stationTable, stretch=1)
        dl.addLayout(split, stretch=1)
        tabs.addTab(diag_page, "标定结果与残差诊断")

        # Sub-tab 2: Run logs
        log_page = QWidget(tabs)
        ll = QVBoxLayout(log_page)
        ll.setContentsMargins(8, 6, 8, 6)
        ll.setSpacing(6)
        self.logEdit = QPlainTextEdit(log_page)
        self.logEdit.setReadOnly(True)
        self.logEdit.setFont(QFont("Consolas", 10))
        ll.addWidget(self.logEdit, stretch=1)

        lbtn_row = QHBoxLayout()
        lbtn_row.addStretch(1)
        clear_btn = QPushButton("清空日志", log_page)
        clear_btn.clicked.connect(self.logEdit.clear)
        lbtn_row.addWidget(clear_btn)
        ll.addLayout(lbtn_row)
        tabs.addTab(log_page, "运行日志与事件记录")
        return tabs

    # ------------------------------------------------------------------
    # Theme & Logging Helpers
    # ------------------------------------------------------------------

    def _apply_theme(self, theme: str) -> None:
        self._theme = "light" if theme == "light" else "dark"
        self.setStyleSheet(LIGHT_STYLE if self._theme == "light" else DARK_STYLE)
        self.themeBtn.setText("切换深色主题" if self._theme == "light" else "切换明亮主题")

    def toggle_theme(self) -> None:
        self._apply_theme("light" if self._theme == "dark" else "dark")

    def _toggle_fullscreen(self) -> None:
        if self.isFullScreen():
            self.showNormal()
        else:
            self.showFullScreen()

    def append_log(self, level: str, msg: str) -> None:
        ts = datetime.now().strftime("%H:%M:%S.%f")[:-3]
        self.logEdit.appendPlainText(f"[{ts}] [{level}] {msg}")
        self.statusBar().showMessage(f"[{level}] {msg}")

    # ------------------------------------------------------------------
    # Port Discovery (reusing fusion_control.port_selector)
    # ------------------------------------------------------------------

    def refresh_serial_ports(self) -> None:
        """Enumerate COM ports via ``fusion_control.port_selector`` + INI memory (zero serial opens)."""
        if str(PROJECT_ROOT) not in sys.path:
            sys.path.insert(0, str(PROJECT_ROOT))
        from serial.tools.list_ports import comports
        from fusion_control.port_selector import (
            choose_chassis_port,
            choose_pen_port,
            rank_and_format_ports,
        )

        ports = list(comports())
        mem = _read_ini_port_memory()
        ranked = rank_and_format_ports(ports)
        best_chassis = choose_chassis_port(
            ports, last_port=mem["last_chassis_port"], last_hwid=mem["last_chassis_hwid"]
        )
        best_pen = choose_pen_port(
            ports,
            exclude_port=best_chassis or "",
            last_port=mem["last_pen_port"],
            last_hwid=mem["last_pen_hwid"],
        )

        self.chassisPortCombo.clear()
        self.penPortCombo.clear()
        for dev, label, _rec in ranked:
            self.chassisPortCombo.addItem(label, dev)
            self.penPortCombo.addItem(label, dev)
        self.chassisPortCombo.addItem("不使用 (手动)", "__NONE__")
        self.penPortCombo.addItem("不使用 (手动)", "__NONE__")

        if best_chassis:
            idx = self.chassisPortCombo.findData(best_chassis)
            if idx >= 0:
                self.chassisPortCombo.setCurrentIndex(idx)
        elif mem["last_chassis_port"]:
            self.chassisPortCombo.setEditText(mem["last_chassis_port"])
        else:
            idx_none = self.chassisPortCombo.findData("__NONE__")
            if idx_none >= 0:
                self.chassisPortCombo.setCurrentIndex(idx_none)

        if best_pen:
            idx = self.penPortCombo.findData(best_pen)
            if idx >= 0:
                self.penPortCombo.setCurrentIndex(idx)
        elif mem["last_pen_port"]:
            self.penPortCombo.setEditText(mem["last_pen_port"])
        else:
            idx_none = self.penPortCombo.findData("__NONE__")
            if idx_none >= 0:
                self.penPortCombo.setCurrentIndex(idx_none)

        if not ranked and (not self.mockCheck.isChecked()):
            self.append_log(
                "WARN",
                "当前未检测到可用串口，可直接点击 [连接相机] 全手动标定、插入设备或开启 [离线仿真 (Mock)]。",
            )

    @staticmethod
    def _selected_port_value(combo: QComboBox) -> str:
        idx = combo.currentIndex()
        data = combo.itemData(idx) if idx >= 0 else None
        if data is not None and combo.currentText() == combo.itemText(idx):
            s = str(data).strip()
            return "" if s == "__NONE__" else s
        txt = combo.currentText().strip()
        if txt.startswith("不使用"):
            return ""
        if "·" in txt:
            return txt.split("·", 1)[0].strip()
        return txt

    def _sync_connection_combo_states(self) -> None:
        ports_en = (not self._hw_connected) and (not self.mockCheck.isChecked())
        for w in (
            self.chassisPortCombo,
            self.penPortCombo,
            self.refreshPortsBtn,
            self.limitModeCombo,
            self.limitRegEdit,
        ):
            w.setEnabled(ports_en)

    def _on_mock_toggled(self, checked: bool) -> None:
        self._is_mock = bool(checked)
        self._sync_connection_combo_states()
        if checked:
            self.tileDriverVal.setText("离线仿真模式")
            _set_dot(self.tileDriverDot, DOT_GREEN)
        else:
            self.tileDriverVal.setText("实机 IRS42 上限 10.0 mm/s")
            _set_dot(self.tileDriverDot, DOT_AMBER)

    def set_mock_camera_pose(self, x_mm: float, y_mm: float = 0.0, yaw_rad: float = 0.0) -> None:
        """Update synthetic camera rover pose `{O}` -> `{V}` for camera-only mock testing."""
        self._mock_cam_pose = (float(x_mm), float(y_mm), float(yaw_rad))

    def _build_current_calib_config(self) -> MountAChessboardCalibConfig:
        """Build `MountAChessboardCalibConfig` reflecting Group 1 manually entered parameters."""
        return MountAChessboardCalibConfig(
            square_size_mm=float(self.squareSizeSpin.value()),
            ref_corner_row=int(self.refRowSpin.value()),
            ref_corner_col=int(self.refColSpin.value()),
            ref_offset_y_mm=float(self.refOffsetYSpin.value()),
            board_thickness_mm=float(self.boardThickSpin.value()),
        )

    # ------------------------------------------------------------------
    # Device Connect / Disconnect (Separated Serial Hardware vs Camera)
    # ------------------------------------------------------------------

    @staticmethod
    def _set_connect_btn_state(btn: QPushButton, text: str, connected: bool) -> None:
        btn.setText(text)
        btn.setProperty("connected", "true" if connected else "false")
        _refresh_widget_style(btn)

    def _abort_running_worker(self) -> None:
        if self._worker is not None and self._worker.isRunning():
            self.trigger_estop()
            self._worker.wait(2000)

    def _sync_tiles_after_disconnect(self) -> None:
        if self._hw_connected or self._cam_connected:
            self._on_telemetry_tick()
            return
        self.tileChassisVal.setText("未连接 (可单独连接)")
        self.tilePenVal.setText("未连接 (可单独连接)")
        self.tileInterlockVal.setText(
            "等待连接" if self.interlockCheck.isChecked() else "已关闭 (自由控制)"
        )
        self.tileVisionVal.setText("相机未连接")
        self.tileImuVal.setText("相机未连接 (开环)")
        for dot in (
            self.tileChassisDot,
            self.tilePenDot,
            self.tileInterlockDot,
            self.tileVisionDot,
            self.tileImuDot,
        ):
            _set_dot(dot, DOT_GRAY)
        if not self._is_mock:
            self.tileDriverVal.setText("实机 IRS42 上限 10.0 mm/s")
            _set_dot(self.tileDriverDot, DOT_AMBER)

    def toggle_connection(self) -> None:
        if self._connected:
            self.disconnect_devices()
        else:
            self.connect_devices()

    def toggle_hardware_connection(self) -> None:
        if self._hw_connected:
            self.disconnect_hardware()
        else:
            self.connect_hardware()

    def toggle_camera_connection(self) -> None:
        if self._cam_connected:
            self.disconnect_camera()
        else:
            self.connect_camera()

    def connect_devices(self) -> None:
        """Convenience wrapper to connect both serial hardware (if selected/mock) and camera."""
        if self.mockCheck.isChecked():
            self.connect_hardware()
            if self._hw_connected:
                self.connect_camera()
            return
        chassis_port = self._selected_port_value(self.chassisPortCombo)
        pen_port = self._selected_port_value(self.penPortCombo)
        if chassis_port or pen_port:
            self.connect_hardware()
            if not self._hw_connected:
                return
        self.connect_camera()

    def connect_hardware(self) -> None:
        """Connect chassis and/or Z-axis serial hardware independently from the camera."""
        if self._hw_connected:
            return
        self._abort_event.clear()
        self._is_mock = self.mockCheck.isChecked()
        self._imu_cfg.enabled = self.imuHoldCheck.isChecked()
        self._imu_cfg.yaw_sign = 1.0 if self.imuSignCombo.currentIndex() == 0 else -1.0
        use_interlock = self.interlockCheck.isChecked()
        chassis_ad: ChassisAdapter | None = None
        pen_ad: PenetrometerAdapter | None = None
        try:
            if self._is_mock:
                chassis_be = MockChassisBridge(
                    initial_x_mm=0.0,
                    initial_y_mm=0.0,
                    initial_yaw_rad=0.0,
                    true_odom_scale=0.96,
                    reported_odom_scale=1.0,
                )
                chassis_be.open()
                self.chassis_backend = chassis_be
                pen_be = MockZAxisAdapter(initial_z_mm=0.0)
                pen_be.open()
                self.pen_backend = pen_be

                def _sim_step(dt_s: float) -> None:
                    with self._cam_lock:
                        chassis_be.step(dt_s)
                        pen_be.step(dt_s)

                chassis_ad = ChassisAdapter(
                    chassis_be,
                    step_hook=_sim_step,
                    imu_heading=self.imu_backend,
                    imu_cfg=self._imu_cfg,
                )
                pen_ad = PenetrometerAdapter(pen_be, limit_mode="mock", step_hook=_sim_step)
                self._step_hook = _sim_step
                banner = "Mock 底盘与 Z 轴已连接 (slip=0.96，相机可独立随时连/断)"
            else:
                chassis_port = self._selected_port_value(self.chassisPortCombo)
                pen_port = self._selected_port_value(self.penPortCombo)
                if not chassis_port and not pen_port:
                    msg = "请至少选择一个底盘串口或 Z 轴串口（若仅需采集画面，请直接点击顶部“连接相机”）。"
                    self.append_log("WARN", msg)
                    if self.interactive_dialogs:
                        QMessageBox.warning(self, "未选择硬件串口", msg)
                    return
                if chassis_port and pen_port and chassis_port.upper() == pen_port.upper():
                    msg = f"底盘串口与 Z 轴串口不能同为 {chassis_port}，请重新选择。"
                    self.append_log("WARN", msg)
                    if self.interactive_dialogs:
                        QMessageBox.warning(self, "串口冲突", msg)
                    return

                limit_reg = int(self.limitRegEdit.text().strip() or "0x0009", 0)
                req_limit_mode = self.limitModeCombo.currentText()

                self.statusBar().showMessage("正在连接底盘/Z 轴串口（不影响相机状态）...")
                QApplication.processEvents()

                chassis_be = None
                if chassis_port:
                    chassis_be = ChassisBridge(chassis_port)
                    chassis_be.open()
                    self.chassis_backend = chassis_be
                    if not chassis_be.wait_for_telemetry(timeout_s=1.5):
                        self.append_log("WARN", f"{chassis_port} 1.5 s 内暂未收到有效底盘回传帧。")

                pen_be = None
                eff_limit_mode = "unused"
                if pen_port:
                    pen_be = RS485ZAxisAdapter(
                        pen_port, parity="auto", upper_limit_register=limit_reg
                    )
                    pen_banner = pen_be.open()
                    self.pen_backend = pen_be
                    self.append_log("INFO", pen_banner)

                    if use_interlock:
                        def _gui_limit_prompt(prompt_text: str) -> str:
                            ret = QMessageBox.warning(
                                self,
                                "顶部限位 DI 未检测到信号 — 安全确认",
                                f"{prompt_text}\n\n"
                                "若尚未排查完毕或不确定探头位置，请点击 No 安全中止！\n"
                                "同时请确认 COM5 IRS42 驱动器 B 相硬件无缺相隐患。",
                                QMessageBox.Yes | QMessageBox.No,
                                QMessageBox.No,
                            )
                            return "y" if ret == QMessageBox.Yes else "n"

                        eff_limit_mode = resolve_interactive_limit_mode(
                            req_limit_mode,
                            pen_be,
                            limit_reg=limit_reg,
                            is_tty=True,
                            input_fn=_gui_limit_prompt,
                        )
                    else:
                        eff_limit_mode = (
                            "encoder_zero_only" if req_limit_mode == "auto" else req_limit_mode
                        )

                if chassis_be is not None:
                    chassis_ad = ChassisAdapter(
                        chassis_be,
                        imu_heading=self.imu_backend,
                        imu_cfg=self._imu_cfg,
                    )
                if pen_be is not None:
                    pen_ad = PenetrometerAdapter(pen_be, limit_mode=eff_limit_mode)
                self._step_hook = None
                c_txt = chassis_port if chassis_port else "未启用(手动)"
                p_txt = pen_port if pen_port else "未启用(手动)"
                banner = f"实机串口已连接: 底盘={c_txt}, Z轴={p_txt}"

            if chassis_ad is not None and pen_ad is not None:
                guard: SafetyInterlockGuard | None = SafetyInterlockGuard(
                    chassis_ad, pen_ad, interlock_enabled=use_interlock
                )
                guarded_chassis: Any = GuardedChassisController(chassis_ad, guard)
                guarded_pen: Any = GuardedPenController(pen_ad, guard)
            else:
                guard = None
                guarded_chassis = chassis_ad
                guarded_pen = pen_ad

            self.chassis_ad = chassis_ad
            self.pen_ad = pen_ad
            self.guard = guard
            self.guarded_chassis = guarded_chassis
            self.guarded_pen = guarded_pen
            self._apply_chassis_linear_calibration()

            self._hw_connected = True
            self._set_connect_btn_state(self.connectBtn, "断开底盘/Z轴", True)

            if not self._telemetry_timer.isActive():
                self._last_sim_t = time.monotonic()
                self._telemetry_timer.start()
            self._on_telemetry_tick()
            self.append_log("INFO", banner)
        except Exception as exc:
            self._cleanup_hardware_backends()
            self.append_log("ERROR", f"连接底盘/Z轴失败: {exc}")
            if self.interactive_dialogs:
                QMessageBox.critical(self, "连接底盘/Z轴失败", str(exc))
        finally:
            self._update_controls_state()

    def _cleanup_hardware_backends(self) -> None:
        for obj_name in ("pen_backend", "chassis_backend"):
            obj = getattr(self, obj_name, None)
            if obj is not None:
                try:
                    obj.close()
                except Exception as exc:
                    logger.debug("Close %s error: %s", obj_name, exc)
                setattr(self, obj_name, None)
        self.chassis_ad = None
        self.pen_ad = None
        self.guard = None
        self.guarded_chassis = None
        self.guarded_pen = None
        self._step_hook = None
        self._hw_connected = False
        self._last_warned_stale_wheels = ()
        if not self._cam_connected:
            self._telemetry_timer.stop()

    def disconnect_hardware(self) -> None:
        self._abort_running_worker()
        self._cleanup_hardware_backends()
        self._set_connect_btn_state(self.connectBtn, "连接底盘/Z轴", False)
        self.tileChassisVal.setText("未连接 (可单独连接)")
        self.tilePenVal.setText("未连接 (可单独连接)")
        self.tileInterlockVal.setText(
            "等待连接" if self.interlockCheck.isChecked() else "已关闭 (自由控制)"
        )
        for dot in (self.tileChassisDot, self.tilePenDot, self.tileInterlockDot):
            _set_dot(dot, DOT_GRAY)
        self._sync_tiles_after_disconnect()
        self._update_controls_state()
        self.append_log("INFO", "已安全断开底盘/Z轴连接。")

    def connect_camera(self) -> None:
        """Connect RealSense D455F RGB-D + optional IMU independently from serial hardware."""
        if self._cam_connected:
            return
        self._abort_event.clear()
        self._is_mock = self.mockCheck.isChecked()
        self._imu_cfg.enabled = self.imuHoldCheck.isChecked()
        self._imu_cfg.yaw_sign = 1.0 if self.imuSignCombo.currentIndex() == 0 else -1.0
        cfg_cur = self._build_current_calib_config()
        imu_be: Any = None
        try:
            if self._is_mock:
                true_T = make_gp290_default_extrinsics(
                    pitch_down_deg=40.0, yaw_deg=-1.0, roll_deg=1.0, t_c2v_mm=(-240.0, 10.0, 450.0)
                )
                cam_be = SyntheticChessboardCamera(
                    square_size_mm=cfg_cur.square_size_mm,
                    ref_row=cfg_cur.ref_corner_row,
                    ref_col=cfg_cur.ref_corner_col,
                    board_thickness_mm=cfg_cur.board_thickness_mm,
                    T_C2V=true_T,
                    pose_provider=self._get_mock_pose,
                    depth_noise_std_mm=0.35,
                )
                self.cam_backend = cam_be
                imu_be = MockImuHeadingAdapter(
                    self._get_mock_pose,
                    wz_provider=self._get_mock_wz,
                    cfg=self._imu_cfg,
                )
                imu_be.open()
                self.imu_backend = imu_be
                banner = "Mock 相机已连接 (D455F 合成标定板 + 虚拟 IMU)"
            else:
                self.statusBar().showMessage("正在连接 RealSense D455F 相机（含自动重试）...")
                QApplication.processEvents()

                cam_be = RealSenseRGBDCamera(warmup_frames=10)
                self.cam_backend = cam_be
                try:
                    imu_be = D455fImuHeadingAdapter(cfg=self._imu_cfg)
                    imu_desc = imu_be.open()
                    self.imu_backend = imu_be
                    self.append_log("IMU", f"已接入 {imu_desc}，正在执行静止零偏校准...")
                except Exception as exc:
                    if imu_be is not None:
                        try:
                            imu_be.close()
                        except Exception:
                            pass
                    imu_be = None
                    self.imu_backend = None
                    self.append_log("WARN", f"D455F IMU 未启用（降级为无 IMU 模式）: {exc}")
                banner = "实机 RealSense D455F 相机已连接（未干扰底盘/Z轴串口）"

            self.cam_ad = CameraAdapter(cam_be)
            if self.chassis_ad is not None:
                self.chassis_ad.set_imu_heading(self.imu_backend, self._imu_cfg)

            self._cam_connected = True
            self._set_connect_btn_state(self.connectCamBtn, "断开相机", True)

            if not self._telemetry_timer.isActive():
                self._last_sim_t = time.monotonic()
                self._telemetry_timer.start()
            self._on_telemetry_tick()
            self.capture_preview_once()
            self._preview_stop.clear()
            self._preview_thread = _PreviewThread(self, self._preview_stop)
            self._preview_thread.payload_ready.connect(self._on_frame_payload)
            self._preview_thread.start()
            self.append_log("INFO", banner)
        except Exception as exc:
            self._cleanup_camera_backends()
            self.append_log("ERROR", f"连接相机失败: {exc}")
            if self.interactive_dialogs:
                QMessageBox.critical(self, "连接相机失败", str(exc))
        finally:
            self._update_controls_state()

    def _cleanup_camera_backends(self) -> None:
        self._preview_stop.set()
        if self._preview_thread is not None:
            self._preview_thread.wait(2000)
            self._preview_thread = None
        if self.chassis_ad is not None:
            self.chassis_ad.set_imu_heading(None)
        for obj_name in ("imu_backend", "cam_backend"):
            obj = getattr(self, obj_name, None)
            if obj is not None:
                try:
                    obj.close()
                except Exception as exc:
                    logger.debug("Close %s error: %s", obj_name, exc)
                setattr(self, obj_name, None)
        self.cam_ad = None
        self._cam_connected = False
        self._recognized_board = None
        with self._preview_lock:
            self._latest_preview_rgbd = None
            self._latest_preview_grid = None
        if not self._hw_connected:
            self._telemetry_timer.stop()

    def disconnect_camera(self) -> None:
        self._abort_running_worker()
        self._cleanup_camera_backends()
        self._set_connect_btn_state(self.connectCamBtn, "连接相机", False)
        self.videoCanvas.clear_image(
            "相机已断开（底盘/Z轴仍保持连接）" if self._hw_connected else "相机已断开"
        )
        self.visionInfoLabel.setText("未连接相机")
        self.boardDetectStatusLbl.setText("步骤1：相机已断开（请连接相机后重新识别标定板）")
        self.tileVisionVal.setText("相机未连接")
        self.tileImuVal.setText("相机未连接 (开环)")
        _set_dot(self.tileVisionDot, DOT_GRAY)
        _set_dot(self.tileImuDot, DOT_GRAY)
        self._sync_tiles_after_disconnect()
        self._update_controls_state()
        self.append_log("INFO", "已安全断开相机连接。")

    def _cleanup_backends(self) -> None:
        self._telemetry_timer.stop()
        self._cleanup_camera_backends()
        self._cleanup_hardware_backends()

    def disconnect_devices(self) -> None:
        self._abort_running_worker()
        self._cleanup_backends()
        self._set_connect_btn_state(self.connectBtn, "连接底盘/Z轴", False)
        self._set_connect_btn_state(self.connectCamBtn, "连接相机", False)
        self.videoCanvas.clear_image("设备已断开")
        self.visionInfoLabel.setText("未连接相机")
        self._sync_tiles_after_disconnect()
        self._update_controls_state()
        self.append_log("INFO", "已安全断开全部设备连接。")

    # ------------------------------------------------------------------
    # Global E-STOP & Worker Execution Helpers
    # ------------------------------------------------------------------

    def trigger_estop(self) -> None:
        self._abort_event.set()
        self._ruler_reply = ""
        self._ruler_event.set()
        self._hover_event.set()
        self._set_hover_waiting_ui(False)

        if self.chassis_backend is not None:
            try:
                self.chassis_backend.stop()
            except Exception as exc:
                logger.error("E-STOP chassis stop failed: %s", exc)
        if self.pen_backend is not None:
            try:
                if hasattr(self.pen_backend, "emergency_stop"):
                    self.pen_backend.emergency_stop()
                elif hasattr(self.pen_backend, "stop_motor"):
                    self.pen_backend.stop_motor(1)
            except Exception as exc:
                logger.error("E-STOP pen stop failed: %s", exc)

        self.append_log("E-STOP", "已触发全局紧急停止：底盘刹车 + Z 轴急停 + 中断当前工作流！")

    def _run_in_worker(
        self,
        task_name: str,
        fn: Callable[[_TaskWorker], Any],
        *,
        owns_camera: bool = False,
    ) -> None:
        if not self._connected:
            self.append_log("WARN", "未连接设备，请先连接或开启 Mock。")
            if self.interactive_dialogs:
                QMessageBox.information(self, "未连接设备", "请先连接设备（或勾选离线仿真 Mock）。")
            return
        if self._task_active:
            self.append_log("WARN", "当前已有任务执行中，请等待完成或触发急停。")
            if self.interactive_dialogs:
                QMessageBox.warning(self, "任务执行中", "当前已有运动/标定任务正在执行，请等待完成或点击急停。")
            return
        if self._worker is not None and self._worker.isRunning():
            self._worker.wait(500)

        self._abort_event.clear()
        self._task_active = True
        self._worker_owns_camera = bool(owns_camera)
        worker = _TaskWorker(task_name, fn, self)
        worker.log_msg.connect(self.append_log)
        worker.progress_ready.connect(self._on_worker_progress)
        worker.frame_ready.connect(self._on_frame_payload)
        worker.ruler_prompt_requested.connect(self._on_ruler_prompt_requested)
        worker.hover_wait_started.connect(self._on_hover_wait_started)
        worker.finished_ok.connect(self._on_worker_finished_ok)
        worker.finished_err.connect(self._on_worker_finished_err)
        worker.finished.connect(self._on_worker_thread_finished)
        self._worker = worker
        self._update_controls_state()
        worker.start()

    def _wait_event_with_abort(self, ev: threading.Event) -> None:
        while not ev.wait(timeout=0.05):
            if self._abort_event.is_set():
                raise RuntimeError("Operation aborted by emergency stop.")
        if self._abort_event.is_set():
            raise RuntimeError("Operation aborted by emergency stop.")

    @Slot(object)
    def _on_worker_progress(self, payload: dict[str, Any]) -> None:
        stage = str(payload.get("stage", ""))
        task_kind = payload.get("task_kind", "")
        if task_kind == "calib":
            idx = int(payload.get("station_idx", 0))
            tot = max(1, int(payload.get("total_stations", 3)))
            stage_map = {
                "moving": f"第 {idx}/{tot} 站：直线退行中 ({payload.get('step_cmd_mm', 0):.0f} mm)...",
                "settling": f"第 {idx}/{tot} 站：刹停消振等待中...",
                "awaiting_ruler": f"第 {idx}/{tot} 站：等待输入首站钢直尺实测 d1_mm...",
                "sampling": f"第 {idx}/{tot} 站：连续采集 10 帧 RGB-D...",
                "station_done": f"第 {idx}/{tot} 站完成 (退距 {payload.get('reverse_odom_mm', 0):.2f} mm)",
            }
            self.calibStageLabel.setText(f"当前阶段：{stage_map.get(stage, stage)}")
            base_pct = int(((idx - 1) / tot) * 90)
            if stage == "sampling":
                base_pct += 15
            elif stage == "station_done":
                base_pct = int((idx / tot) * 90)
            self.calibProgressBar.setValue(min(95, max(0, base_pct)))
        elif task_kind == "manual_capture":
            idx = int(payload.get("station_idx", 1))
            cap = int(payload.get("captured", 0))
            req = max(1, int(payload.get("required", 10)))
            self.calibProgressBar.setValue(min(95, int(100 * cap / req)))
            self.calibStageLabel.setText(f"当前阶段：手动第 {idx} 站采样 ({cap}/{req} 帧)...")
        elif task_kind == "pen":
            self.vpStageLbl.setText(f"当前阶段：{stage}")
            if "dx_mm" in payload and "dy_mm" in payload:
                dx = float(payload["dx_mm"])
                dy = float(payload["dy_mm"])
                rad = float(payload.get("radial_err_mm", math.hypot(dx, dy)))
                self.vpDxDyLbl.setText(
                    f"目标偏差：dx = {dx:+.1f} mm , dy = {dy:+.1f} mm , 径向 = {rad:.2f} mm"
                )
            if "z_dev_mm" in payload and payload["z_dev_mm"] is not None:
                zdev = float(payload["z_dev_mm"])
                self.vpZDevLbl.setText(f"平面/异物监测：Z_V = {zdev:+.2f} mm (阈值 ±10.0 mm)")
            latch_txt = "已锁存盲区里程计" if payload.get("latched") else "视觉实时追踪"
            regime = str(payload.get("regime", "--"))
            self.vpLatchLbl.setText(f"锁存与速度：{latch_txt} · 控制律 = {regime}")
        elif task_kind == "target_x":
            if "dx_mm" in payload:
                dx = float(payload["dx_mm"])
                dy = payload.get("dy_mm")
                dy_txt = f", 参考 dy={float(dy):+.1f} mm" if dy is not None else ""
                traveled = payload.get("traveled_mm")
                target_mm = payload.get("target_mm") or payload.get("target_dx_mm") or payload.get("initial_dx_mm")
                pct_txt = ""
                if traveled is not None and target_mm is not None and abs(float(target_mm)) > 1e-3:
                    pct = int(min(99.0, max(0.0, 100.0 * abs(float(traveled)) / abs(float(target_mm)))))
                    self.targetMoveProgressBar.setValue(pct)
                    pct_txt = f" ({pct}%)"
                tr_txt = f" (已走 {float(traveled):+.1f} mm)" if traveled is not None else ""
                stale_w = [str(w) for w in (payload.get("stale_wheels") or ()) if str(w)]
                stale_txt = f" [缺{''.join(stale_w)}轮降级]" if stale_w else ""
                self.targetMoveStatusLbl.setText(
                    f"步骤4 执行中{pct_txt} ({stage})：剩余 dx={dx:+.1f} mm{tr_txt}{dy_txt}{stale_txt}"
                )
        elif task_kind == "manual_dist":
            if "traveled_mm" in payload:
                target_mm = float(payload.get("target_mm", 0.0))
                traveled_mm = float(payload["traveled_mm"])
                remaining_mm = float(payload.get("remaining_mm", 0.0))
                cmd_vx = float(payload.get("cmd_vx_mm_s", 0.0))
                stale_w = [str(w) for w in (payload.get("stale_wheels") or ()) if str(w)]
                stale_txt = f" [缺{''.join(stale_w)}轮降级]" if stale_w else ""
                pct = int(min(99.0, max(0.0, 100.0 * abs(traveled_mm) / max(abs(target_mm), 1e-3))))
                self.manDistProgressBar.setValue(pct)
                self.manDistStatusLbl.setText(
                    f"定距执行中 ({pct}%)：已走 {traveled_mm:+.1f} / {target_mm:+.1f} mm，"
                    f"剩余 {remaining_mm:+.1f} mm，速度 {cmd_vx:+.1f} mm/s{stale_txt}"
                )
                self.statusBar().showMessage(
                    f"[底盘定距] 已走 {traveled_mm:+.1f} mm / 目标 {target_mm:+.1f} mm ({cmd_vx:+.1f} mm/s){stale_txt}"
                )

    @Slot(object, str, object, object, bool)
    def _on_frame_payload(
        self,
        rgb: np.ndarray,
        info_str: str,
        diag: dict[str, Any],
        hud_lines: list[tuple[str, QColor]],
        vision_frozen: bool,
    ) -> None:
        if not self._cam_connected:
            return
        qimg = rgb_overlay_payload_to_qimage(rgb, hud_lines, vision_frozen)
        self.videoCanvas.set_image(qimg)
        self.visionInfoLabel.setText(info_str)
        if self._worker is None or not self._worker.isRunning():
            if self._recognized_board is None:
                if diag.get("detected"):
                    self.boardDetectStatusLbl.setText(
                        "步骤1：实时已发现 GP290 11×8（88角点），点击“1. 识别标定板”可锁定坐标或直接选点"
                    )
                else:
                    self.boardDetectStatusLbl.setText(
                        "步骤1：实时画面未检出 GP290 11×8 标定板（请调整位置或光照）"
                    )
            if "dx_mm" in diag and "dy_mm" in diag:
                dx, dy = diag["dx_mm"], diag["dy_mm"]
                self.vpDxDyLbl.setText(
                    f"目标偏差：dx = {dx:+.1f} mm , dy = {dy:+.1f} mm , 径向 = {math.hypot(dx, dy):.2f} mm"
                )
            if "z_dev_mm" in diag:
                self.vpZDevLbl.setText(
                    f"平面/异物监测：Z_V = {diag['z_dev_mm']:+.2f} mm (阈值 ±10.0 mm)"
                )

    def _cache_preview_state(self, rgbd: AlignedRGBD, grid: np.ndarray | None) -> None:
        with self._preview_lock:
            self._latest_preview_rgbd = rgbd
            self._latest_preview_grid = grid.copy() if grid is not None else None

    def _snapshot_preview_params(self) -> dict[str, Any]:
        return {
            "view_mode": "depth" if self.viewModeCombo.currentIndex() == 1 else "color",
            "show_overlay": self.overlayCheck.isChecked(),
            "calib_data": dict(self._calib_data) if self._calib_data is not None else None,
            "vision_frozen": bool(self.guard.vision_frozen) if self.guard is not None else False,
            "ref_row": int(self.refRowSpin.value()),
            "ref_col": int(self.refColSpin.value()),
            "selected_target": dict(self._selected_target) if self._selected_target is not None else None,
            "show_corner_indices": bool(self.showCornerIdxCheck.isChecked()),
        }

    def _render_frame_to_canvas(self, rgbd: AlignedRGBD, *, pre_grid: np.ndarray | None = None) -> dict[str, Any]:
        params = self._snapshot_preview_params()
        rgb, info_str, diag, hud_lines, frozen = prepare_rgbd_overlay_payload(
            rgbd,
            view_mode=params["view_mode"],
            show_overlay=params["show_overlay"],
            calib_data=params["calib_data"],
            vision_frozen=params["vision_frozen"],
            pre_grid=pre_grid,
            ref_row=params["ref_row"],
            ref_col=params["ref_col"],
            selected_target=params["selected_target"],
            show_corner_indices=params["show_corner_indices"],
        )
        grid_arr = diag.pop("grid", None)
        self._cache_preview_state(rgbd, grid_arr if grid_arr is not None else pre_grid)
        self._on_frame_payload(rgb, info_str, diag, hud_lines, frozen)
        return diag

    def capture_preview_once(self) -> None:
        """Grab and display one aligned frame immediately (used on initial camera connect)."""
        if (not self._cam_connected) or self.cam_ad is None:
            return
        try:
            with self._cam_lock:
                rgbd = self.cam_ad.get_aligned_rgbd(timeout_ms=250)
        except Exception:
            return
        self._render_frame_to_canvas(rgbd)

    @Slot(float)
    def _on_ruler_prompt_requested(self, reverse_odom_mm: float) -> None:
        txt, ok = QInputDialog.getText(
            self,
            "第 1 站钢直尺实测确认 (d1_mm)",
            f"底盘反馈首站退行里程：{reverse_odom_mm:.2f} mm。\n"
            "请输入地面钢直尺实测退行距离 d1_mm（mm），直接点 OK 留空或 Cancel 则采用底盘反馈：",
        )
        self._ruler_reply = txt.strip() if ok else ""
        self._ruler_event.set()

    @Slot(float, float)
    def _on_hover_wait_started(self, z_hover_mm: float, clearance_mm: float) -> None:
        self._set_hover_waiting_ui(True)
        self.vpStageLbl.setText(
            f"当前阶段：Verify 悬停等待测量 (Z={z_hover_mm:.2f} mm, 离地={clearance_mm:.2f} mm)"
        )
        self.append_log(
            "VERIFY",
            f"探头已悬停在 Z={z_hover_mm:.2f} mm（预计离地 {clearance_mm:.2f} mm），请用塞尺测完后点击绿色/橙色按钮回顶。",
        )

    def _set_hover_waiting_ui(self, waiting: bool) -> None:
        self._awaiting_hover_confirm = bool(waiting)
        self.confirmHoverRetractBtn.setEnabled(bool(waiting))
        self.confirmHoverRetractBtn.setProperty("awaiting", "true" if waiting else "false")
        _refresh_widget_style(self.confirmHoverRetractBtn)

    @Slot()
    def _on_worker_thread_finished(self) -> None:
        if self._task_active or self._worker_owns_camera:
            self._task_active = False
            self._worker_owns_camera = False
            self._update_controls_state()

    @Slot(str, object)
    def _on_worker_finished_ok(self, task_name: str, result: Any) -> None:
        if self._worker is not None and self._worker.isRunning():
            self._worker.wait(500)
        self._task_active = False
        self._worker_owns_camera = False
        self._set_hover_waiting_ui(False)
        self._update_controls_state()
        self.refresh_audit_table()

        if task_name == "home_top":
            if self.guard is not None and self.guard.interlock_enabled:
                self.append_log("INFO", "Z 轴已回到顶部零点 0.0 mm，安全互锁与视觉已解除锁定。")
            else:
                self.append_log("INFO", "Z 轴已回到顶部零点 0.0 mm。")
        elif task_name == "board_retract":
            if self.guard is not None and self.guard.interlock_enabled:
                self.append_log("INFO", "贴板完成：Z 轴已慢速回到顶部零点 0.0 mm，互锁与视觉已解除。")
            else:
                self.append_log("INFO", "贴板完成：Z 轴已慢速回到顶部零点 0.0 mm。")
        elif task_name == "imu_calib":
            st_imu = result
            self.append_log(
                "IMU",
                f"D455F IMU 静止零偏校准完成 (pitch={st_imu.pitch_deg:+.1f}°, "
                f"roll={st_imu.roll_deg:+.1f}°, Δψ={st_imu.yaw_deg:+.2f}°)。",
            )
        elif task_name == "jog_step":
            self.append_log("INFO", f"Z 轴微步定位完成：当前行程 {float(result):.2f} mm。")
        elif task_name == "board_hover":
            self.append_log(
                "INFO",
                f"贴板悬停就位：当前 Z={float(result):.2f} mm（请将 GP290 C7 对准探头粘牢，再点击“贴板完成 → 回顶”）。",
            )
        elif task_name == "capture_station":
            self._captured_stations.append(dict(result))
            self.manualDistInputEdit.clear()
            self.manualLatInputEdit.clear()
            self._refresh_manual_stations_table()
            if self.manualStationsTable.rowCount() > 0:
                self.manualStationsTable.selectRow(self.manualStationsTable.rowCount() - 1)
            self._update_controls_state()
            self.calibProgressBar.setValue(100)
            self.calibStageLabel.setText(
                f"当前阶段：第 {result['station_idx']} 站采样完成（{len(result['corner_indices'])} 角点）"
            )
            step_str = f"{result['step_delta_mm']:.1f}" if result.get("step_delta_mm") is not None else "--"
            cum_str = (
                f"{result['measured_reverse_mm']:.2f}"
                if result.get("measured_reverse_mm") is not None
                else "--"
            )
            self.append_log(
                "CALIB",
                f"已采集手动站 #{result['station_idx']}：{len(result['corner_indices'])} 角点, "
                f"Δd={step_str} mm, 累计={cum_str} mm, Δy={result.get('measured_lateral_mm', 0.0):.1f} mm, "
                f"row0={result.get('row0_3d_dist_mm') or 0.0:.2f} mm",
            )
        elif task_name == "auto_calib":
            raw_stations = result.pop("_raw_stations", None)
            if raw_stations is not None:
                self._captured_stations = list(raw_stations)
                self._refresh_manual_stations_table()
                self._update_controls_state()
            self.calibProgressBar.setValue(100)
            self.calibStageLabel.setText(f"当前阶段：标定完成 -> {result.get('saved_yaml_path', '')}")
            self._populate_calib_diagnostics(result)
            yaml_path = str(result.get("saved_yaml_path", ""))
            if yaml_path:
                self.calibLoadEdit.setText(yaml_path)
            self._apply_loaded_calib(result)
            self.append_log(
                "CALIB",
                f"3 站标定完成！odom_slip_scale={result['odom_slip_scale']:.5f}, "
                f"3D RMS={result['residual_rms_3d_mm']:.2f} mm, yaw_drift={result['max_yaw_drift_deg']:.3f} deg",
            )
        elif task_name == "target_move_x":
            fin_dx = result.get("final_dx_mm")
            odom_dx = result.get("odom_delta_x_mm", 0.0)
            elapsed_s = float(result.get("elapsed_s", 0.0))
            raw_src = str(result.get("odom_source") or "")
            src_map = {
                "sdo_velocity": "SDO 0.1rpm",
                "sdo_velocity_partial": "SDO 余轮降级",
                "legacy_vx_mm_s": "标帧 1mm/s",
                "mock": "Mock",
            }
            src_lbl = src_map.get(raw_src, raw_src or "未知")
            stale_w = [str(w) for w in (result.get("stale_wheels") or ()) if str(w)]
            if stale_w:
                src_lbl = f"{src_lbl}(缺{''.join(stale_w)}轮)"
            fin_str = f"{float(fin_dx):+.1f} mm" if fin_dx is not None else "--"
            self.targetMoveProgressBar.setValue(100)
            self.targetMoveStatusLbl.setText(
                f"步骤4 完成 ({result.get('execution_mode')})：实走里程 {float(odom_dx):+.1f} mm，"
                f"剩余 dx={fin_str}，耗时 {elapsed_s:.2f} s，数据源 {src_lbl}（Z 轴未动）"
            )
            self.append_log(
                "TARGET_X",
                f"目标 X 向对位完成：mode={result.get('execution_mode')}, "
                f"init_dx={result.get('initial_dx_mm', 0.0):+.1f} mm, "
                f"odom_dx={float(odom_dx):+.1f} mm, final_dx={fin_str}, "
                f"elapsed={elapsed_s:.2f} s, odom_source={src_lbl}, "
                f"blind_completed={result.get('blind_zone_completed')}",
            )
        elif task_name == "manual_dist_move":
            raw_src = str(result.get("odom_source") or "")
            src_map = {
                "sdo_velocity": "SDO 0.1rpm",
                "sdo_velocity_partial": "SDO 余轮降级",
                "legacy_vx_mm_s": "标帧 1mm/s",
                "mock": "Mock",
            }
            src_lbl = src_map.get(raw_src, raw_src or "未知")
            stale_w = [str(w) for w in (result.get("stale_wheels") or ()) if str(w)]
            if stale_w:
                src_lbl = f"{src_lbl}(缺{''.join(stale_w)}轮)"
            self.manDistProgressBar.setValue(100)
            self.manDistStatusLbl.setText(
                f"定距完成：指令 {result.get('target_mm', 0.0):+.1f} mm，"
                f"实测里程 {result.get('actual_odom_mm', 0.0):+.1f} mm，"
                f"耗时 {result.get('elapsed_s', 0.0):.2f} s，数据源 {src_lbl}"
            )
            self.append_log(
                "CHASSIS",
                f"定距移动完成：指令 {result.get('target_mm', 0.0):+.1f} mm, "
                f"实测里程 {result.get('actual_odom_mm', 0.0):+.1f} mm, "
                f"耗时 {result.get('elapsed_s', 0.0):.2f} s, 数据源={src_lbl}",
            )
        elif task_name == "visual_pen":
            plunge = result.get("plunge", {})
            self.vpStageLbl.setText(f"当前阶段：全部完成 ({result.get('mode')})")
            self.append_log(
                "COMPLETE",
                f"视觉引导对位贯入完成！radial_err={result.get('final_radial_err_mm', 0.0):.2f} mm, "
                f"clearance={plunge.get('clearance_above_ground_mm', 0.0):.2f} mm, "
                f"top_limit={plunge.get('top_upper_limit_triggered')}",
            )

    @Slot(str, str, bool)
    def _on_worker_finished_err(self, task_name: str, err_msg: str, is_interlock: bool) -> None:
        if self._worker is not None and self._worker.isRunning():
            self._worker.wait(500)
        self._task_active = False
        self._worker_owns_camera = False
        self._set_hover_waiting_ui(False)
        self._update_controls_state()
        self.refresh_audit_table()
        lvl = "INTERLOCK" if is_interlock else "ERROR"
        self.append_log(lvl, f"[{task_name}] {err_msg}")
        if task_name in ("auto_calib", "capture_station"):
            self.calibStageLabel.setText(f"当前阶段：中断/失败 ({err_msg})")
        elif task_name == "target_move_x":
            self.targetMoveStatusLbl.setText(f"步骤4 中断/失败：{err_msg}")
        elif task_name == "manual_dist_move":
            self.manDistStatusLbl.setText(f"定距已中断/停止：{err_msg}")
        elif task_name == "visual_pen":
            self.vpStageLbl.setText(f"当前阶段：中断/失败 ({err_msg})")
        if self.interactive_dialogs:
            QMessageBox.warning(self, f"操作未完成 ({lvl})", err_msg)

    # ------------------------------------------------------------------
    # Periodic Telemetry & Camera Preview
    # ------------------------------------------------------------------

    @Slot()
    def _on_telemetry_tick(self) -> None:
        if not (self._hw_connected or self._cam_connected):
            return
        now = time.monotonic()
        dt = min(0.2, max(0.0, now - self._last_sim_t))
        self._last_sim_t = now

        worker_busy = bool(self._task_active)
        if self._is_mock and (not worker_busy) and self._step_hook is not None and dt > 0.0:
            self._step_hook(dt)

        odom: ChassisOdomState | None = (
            self.chassis_ad.get_odom_state() if self.chassis_ad is not None else None
        )
        pen_st: PenStatus | None = self.pen_ad.read_status() if self.pen_ad is not None else None
        top_ok = bool(
            self.guard is not None
            and pen_st is not None
            and pen_st.fresh
            and not pen_st.moving
            and pen_st.position_mm is not None
            and (-2.0 <= pen_st.position_mm <= self.guard.top_safe_tol_mm)
            and pen_st.upper_limit_triggered
        )

        # Chassis tile
        if not self._hw_connected:
            self.tileChassisVal.setText("未连接 (可单独连接)")
            _set_dot(self.tileChassisDot, DOT_GRAY)
        elif odom is not None:
            state_str = "静止" if odom.stationary else "运行中"
            stale_w = tuple(str(w) for w in (getattr(odom, "stale_wheels", ()) or ()) if str(w))
            stale_suffix = f"·缺{''.join(stale_w)}轮" if stale_w else ""
            self.tileChassisVal.setText(
                f"X={odom.x_mm:+.1f} Y={odom.y_mm:+.1f} Vx={odom.vx_mm_s:+.0f} ({state_str}){stale_suffix}"
            )
            _set_dot(self.tileChassisDot, DOT_AMBER if (stale_w or not odom.stationary) else DOT_GREEN)
            if stale_w != self._last_warned_stale_wheels:
                if stale_w:
                    miss_str = "、".join(stale_w)
                    if odom.odom_source == "sdo_velocity_partial":
                        self.append_log(
                            "WARN",
                            f"检测到 {miss_str} 轮 CAN SDO 离线/过期（导致下位机 24B 帧速度归零），"
                            "上位机已自动切换至左右平衡余轮 SDO 0.1rpm 合成里程计（请尽快排查该轮 CAN/供电线束）。",
                        )
                    else:
                        self.append_log(
                            "WARN",
                            f"检测到 {miss_str} 轮 CAN SDO 离线/过期，里程计来源={odom.odom_source}，请检查对应轮 CAN/供电。",
                        )
                elif self._last_warned_stale_wheels:
                    self.append_log("INFO", "四轮 CAN SDO 已全部恢复在线，里程计已切回完整 4 轮 SDO 0.1rpm。")
                self._last_warned_stale_wheels = stale_w
        else:
            self.tileChassisVal.setText("未启用 (手动推车)")
            _set_dot(self.tileChassisDot, DOT_GRAY)

        # Pen tile
        if not self._hw_connected:
            self.tilePenVal.setText("未连接 (可单独连接)")
            _set_dot(self.tilePenDot, DOT_GRAY)
        elif pen_st is not None:
            pos_str = f"{pen_st.position_mm:.2f} mm" if pen_st.position_mm is not None else "读取失败"
            lim_str = "顶限位正常" if pen_st.upper_limit_triggered else "未在顶限位"
            self.tilePenVal.setText(f"Z={pos_str} · {lim_str}")
            _set_dot(
                self.tilePenDot,
                DOT_GREEN
                if (
                    pen_st.fresh
                    and not pen_st.moving
                    and pen_st.position_mm is not None
                    and (-2.0 <= pen_st.position_mm <= 0.5)
                    and pen_st.upper_limit_triggered
                )
                else DOT_AMBER,
            )
        else:
            self.tilePenVal.setText("未启用 (手填 s_ground)")
            _set_dot(self.tilePenDot, DOT_GRAY)

        # Interlock tile
        if self.guard is None or not self.guard.interlock_enabled:
            self.tileInterlockVal.setText("已关闭 (自由控制)")
            _set_dot(self.tileInterlockDot, DOT_GRAY)
        elif top_ok and odom is not None and odom.stationary:
            self.tileInterlockVal.setText("底盘允许 · 贯入允许")
            _set_dot(self.tileInterlockDot, DOT_GREEN)
        elif not top_ok:
            self.tileInterlockVal.setText("底盘锁止 (探头离顶)")
            _set_dot(self.tileInterlockDot, DOT_RED)
        else:
            self.tileInterlockVal.setText("贯入锁止 (底盘未停稳)")
            _set_dot(self.tileInterlockDot, DOT_AMBER)

        # Vision freeze tile
        if not self._cam_connected:
            self.tileVisionVal.setText("相机未连接")
            _set_dot(self.tileVisionDot, DOT_GRAY)
        else:
            frozen = bool(self.guard.vision_frozen) if self.guard is not None else False
            self.tileVisionVal.setText("视觉已冻结" if frozen else "正常追踪")
            _set_dot(self.tileVisionDot, DOT_AMBER if frozen else DOT_GREEN)

        # Speed clamp tile
        if (not self._is_mock) and self.pen_ad is not None:
            n_clamp = len(self.pen_ad.speed_clamp_events)
            self.tileDriverVal.setText(f"上限 10.0 mm/s (已限幅 {n_clamp} 次)")

        # D455F IMU heading tile
        if not self._cam_connected:
            self.tileImuVal.setText("相机未连接 (开环)")
            _set_dot(self.tileImuDot, DOT_GRAY)
        elif self.imu_backend is None:
            self.tileImuVal.setText("未检测到 IMU (开环)")
            _set_dot(self.tileImuDot, DOT_GRAY)
        else:
            imu_st: ImuHeadingState = self.imu_backend.get_state()
            if not imu_st.fresh:
                self.tileImuVal.setText("信号中断 (降级开环)")
                _set_dot(self.tileImuDot, DOT_RED)
            elif not imu_st.calibrated:
                self.tileImuVal.setText("静止零偏校准中...")
                _set_dot(self.tileImuDot, DOT_AMBER)
            elif self._imu_cfg.enabled:
                self.tileImuVal.setText(f"Δψ={imu_st.yaw_deg:+.2f}° · 防偏开")
                _set_dot(self.tileImuDot, DOT_GREEN)
            else:
                self.tileImuVal.setText(f"Δψ={imu_st.yaw_deg:+.2f}° · 仅监测")
                _set_dot(self.tileImuDot, DOT_AMBER)

    def _update_controls_state(self) -> None:
        busy = bool(self._task_active)
        has_cam = self._cam_connected and (not busy) and (self.cam_ad is not None)
        has_chassis = self._hw_connected and (not busy) and (self.guarded_chassis is not None)
        has_pen = self._hw_connected and (not busy) and (self.guarded_pen is not None)

        self.mockCheck.setEnabled(not self._connected)
        self._sync_connection_combo_states()
        self.connectBtn.setEnabled(not busy)
        self.connectCamBtn.setEnabled(not busy)

        for btn in (
            self.homeTopBtn,
            self.jogDownBtn,
            self.jogUpBtn,
            self.confirmGroundBtn,
            self.boardHoverBtn,
            self.boardRetractBtn,
        ):
            btn.setEnabled(has_pen)

        for btn in (
            self.quickFwdBtn,
            self.quickStopBtn,
            self.quickBwdBtn,
            self.manFwdBtn,
            self.manBwdBtn,
            self.manLeftBtn,
            self.manRightBtn,
            self.manStopBtn,
            self.manMoveFwdDistBtn,
            self.manMoveBwdDistBtn,
            self.manReturnZeroBtn,
            self.manZeroOdomBtn,
            self.moveToTargetXBtn,
        ):
            btn.setEnabled(has_chassis)

        # Keep stop button enabled whenever chassis is connected, even while moving!
        chassis_alive = bool(self._hw_connected and self.guarded_chassis is not None)
        self.manDistStopBtn.setEnabled(chassis_alive)
        self.targetMoveStopBtn.setEnabled(chassis_alive)
        for b in self._manual_dist_preset_btns:
            b.setEnabled(not busy)

        self.detectBoardBtn.setEnabled(has_cam)
        self.showCornerIdxCheck.setEnabled(not busy)
        self.pickCornerTargetBtn.setEnabled(not busy)
        self.clearTargetBtn.setEnabled(not busy)
        self.calcTargetXyzBtn.setEnabled(not busy)
        self.targetXyzSourceCombo.setEnabled(not busy)
        self.captureStationBtn.setEnabled(has_cam)
        self.startCalibBtn.setEnabled(
            has_cam and has_chassis and has_pen and (self.guard is not None)
        )
        self.startPenBtn.setEnabled(has_cam and has_chassis and has_pen and (self.guard is not None))
        self.imuCalibBtn.setEnabled(has_chassis and self._cam_connected and self.imu_backend is not None)

        self.interlockCheck.setEnabled(not busy)
        self.boardHoverSpeedSpin.setEnabled(not busy)
        for w in (
            self.targetSnapCornerCheck,
            self.targetRowSpin,
            self.targetColSpin,
            self.targetMoveDxSpin,
            self.targetMoveSpeedSpin,
            self.targetMoveModeCombo,
            self.chassisDirModeCombo,
            self.chassisDistScaleSpin,
            self.manFwdSpeedSpin,
            self.manBwdSpeedSpin,
            self.manDistSpin,
            self.manVxSpin,
            self.manWzSpin,
        ):
            w.setEnabled(not busy)

        has_stations = len(self._captured_stations) > 0
        for w in (
            self.sGroundSpin,
            self.boardThickSpin,
            self.squareSizeSpin,
            self.refRowSpin,
            self.refColSpin,
            self.refOffsetYSpin,
            self.distEntryModeCombo,
            self.manualDistInputEdit,
            self.manualLatInputEdit,
            self.loadRawStationsBtn,
            self.manualStationsTable,
            self.calibOutEdit,
            self.browseOutBtn,
        ):
            w.setEnabled(not busy)
        self.deleteStationBtn.setEnabled((not busy) and has_stations)
        self.clearStationsBtn.setEnabled((not busy) and has_stations)
        self.saveRawStationsBtn.setEnabled((not busy) and has_stations)
        self.solveManualBtn.setEnabled((not busy) and len(self._captured_stations) >= 2)

    # ------------------------------------------------------------------
    # Tab 1 Actions (Functions 2 & 3)
    # ------------------------------------------------------------------

    def on_home_top_clicked(self) -> None:
        if (not self._hw_connected) or self.guarded_pen is None:
            return

        def _job(_w: _TaskWorker) -> PenStatus:
            return self.guarded_pen.home_to_top(
                speed_mm_s=35.0, abort_check=lambda: self._abort_event.is_set()
            )

        self._run_in_worker("home_top", _job)

    def on_jog_clicked(self, direction: float) -> None:
        if (not self._hw_connected) or self.guarded_pen is None:
            return
        step = float(self.jogStepSpin.value()) * float(direction)
        speed = float(self.jogSpeedSpin.value())

        def _job(_w: _TaskWorker) -> float:
            return self.guarded_pen.jog_step_mm(
                step_mm=step,
                speed_mm_s=speed,
                abort_check=lambda: self._abort_event.is_set(),
            )

        self._run_in_worker("jog_step", _job)

    def on_confirm_ground_clicked(self) -> None:
        if (not self._hw_connected) or self.guarded_pen is None:
            return
        st = self.guarded_pen.read_status()
        pos = float(st.position_mm or 0.0)
        if pos <= 5.0:
            self.append_log("WARN", f"当前 Z 轴行程 {pos:.2f} mm <= 5.0 mm，无法设为地面零位。")
            if self.interactive_dialogs:
                QMessageBox.warning(
                    self,
                    "地面行程过小",
                    f"当前 Z 轴行程 {pos:.2f} mm <= 5.0 mm，请先微步下行确认探针轻触地面或塞尺再保存。",
                )
            return
        self.sGroundSpin.setValue(pos)
        self.append_log("INFO", f"已保存地面触地行程 s_ground_mm = {pos:.2f} mm。")

    def on_board_hover_clicked(self) -> None:
        if (not self._hw_connected) or self.guarded_pen is None:
            return
        s_ground = float(self.sGroundSpin.value())
        hover_target = s_ground - 1.5
        speed = float(self.boardHoverSpeedSpin.value())
        if hover_target <= 1.0:
            self.append_log("WARN", f"悬停目标 {hover_target:.2f} mm <= 1.0 mm，参数无效。")
            if self.interactive_dialogs:
                QMessageBox.warning(self, "参数无效", f"悬停目标 {hover_target:.2f} mm <= 1.0 mm，请先设定正确的 s_ground_mm。")
            return

        def _job(_w: _TaskWorker) -> float:
            if (
                self.guard is not None
                and self.guard.interlock_enabled
                and self.guarded_chassis is not None
            ):
                self.guarded_chassis.brake_and_lock(settle_s=0.1)
            return self.guarded_pen.move_to_position_mm(
                hover_target,
                speed_mm_s=speed,
                abort_check=lambda: self._abort_event.is_set(),
            )

        self._run_in_worker("board_hover", _job)

    def on_board_retract_clicked(self) -> None:
        if (not self._hw_connected) or self.guarded_pen is None:
            return
        speed = float(self.boardHoverSpeedSpin.value())

        def _job(_w: _TaskWorker) -> PenStatus:
            return self.guarded_pen.home_to_top(
                speed_mm_s=speed, abort_check=lambda: self._abort_event.is_set()
            )

        self._run_in_worker("board_retract", _job)

    def _on_interlock_toggled(self, checked: bool) -> None:
        if self.guard is not None:
            self.guard.set_interlock_enabled(checked)
            self.refresh_audit_table()
            self._on_telemetry_tick()
        else:
            self.tileInterlockVal.setText("等待连接" if checked else "已关闭 (自由控制)")
            _set_dot(self.tileInterlockDot, DOT_GRAY)
        self.append_log(
            "INTERLOCK" if checked else "INFO",
            "双向安全互锁已开启（将限制底盘与 Z 轴联动并触发视觉冻结）"
            if checked
            else "双向安全互锁已关闭（底盘与 Z 轴可自由独立运动，请人工注意行程间隙）",
        )

    def _on_imu_settings_changed(self, *_args: Any) -> None:
        enabled = self.imuHoldCheck.isChecked()
        sign = 1.0 if self.imuSignCombo.currentIndex() == 0 else -1.0
        self._imu_cfg.enabled = enabled
        self._imu_cfg.yaw_sign = sign
        if self.imu_backend is not None and hasattr(self.imu_backend, "set_yaw_sign"):
            self.imu_backend.set_yaw_sign(sign)
        if self._connected:
            mode_txt = "开启航向闭环防偏" if enabled else "关闭闭环（仅监测）"
            self.append_log("IMU", f"IMU 设置更新: {mode_txt}, yaw_sign={sign:+.0f}")
            self._on_telemetry_tick()

    def on_imu_calibrate_clicked(self) -> None:
        if (
            (not self._hw_connected)
            or (not self._cam_connected)
            or self.imu_backend is None
            or self.chassis_ad is None
        ):
            return
        if not self.chassis_ad.is_stationary():
            self.append_log("WARN", "底盘尚未刹停静止，请先停稳后再执行 IMU 静止零偏校准。")
            if self.interactive_dialogs:
                QMessageBox.warning(self, "底盘未静止", "请先刹停底盘并保持车体静止，再执行 IMU 静止校零。")
            return

        def _job(_w: _TaskWorker) -> ImuHeadingState:
            return self.imu_backend.calibrate_stationary(
                duration_s=self._imu_cfg.bias_calib_s,
                timeout_s=3.0,
                abort_check=lambda: self._abort_event.is_set(),
            )

        self._run_in_worker("imu_calib", _job)

    def _on_browse_calib_save(self) -> None:
        path, _ = QFileDialog.getSaveFileName(
            self,
            "保存标定结果 YAML",
            self.calibOutEdit.text() or str(DEFAULT_CALIB_YAML),
            "YAML (*.yaml *.yml)",
        )
        if path:
            self.calibOutEdit.setText(path)

    def _on_manual_calib_move(self, direction: float) -> None:
        if (not self._hw_connected) or self.guarded_chassis is None:
            return
        vx = float(self.manualDriveSpeedSpin.value()) * float(direction)
        try:
            sent_vx, sent_wz = self.guarded_chassis.set_velocity_mm_s(vx, 0.0, duration_s=0.6)
            self.append_log("CHASSIS", f"手动标定发速: vx={sent_vx:.1f} mm/s, wz={sent_wz:.3f} rad/s")
        except SafetyInterlockError as exc:
            self.append_log("INTERLOCK", str(exc))
            self.refresh_audit_table()
            if self.interactive_dialogs:
                QMessageBox.warning(self, "双向互锁已拦截底盘运动", str(exc))

    def _update_manual_stage_label(self) -> None:
        n = len(self._captured_stations)
        filled = sum(1 for st in self._captured_stations if st.get("measured_reverse_mm") is not None)
        if n == 0:
            self.manualStageLabel.setText(
                "手动站数：0 站（停稳后采集 >=2 站，可后期填表或存 JSON 离线解算）"
            )
        elif n < 2:
            self.manualStageLabel.setText(
                f"手动站数：{n} 站（已填 {filled}/{n}），请前后移动底盘后再采至少 {2 - n} 站"
            )
        elif filled < n:
            self.manualStageLabel.setText(
                f"手动站数：{n} 站（已填实测退距 {filled}/{n} 站），填满各站实测退距后即可解算"
            )
        else:
            self.manualStageLabel.setText(
                f"手动站数：{n} 站（实测退距已全部填妥 {filled}/{n}），可点击解算！"
            )

    def _refresh_manual_stations_table(self) -> None:
        self._syncing_station_table = True
        try:
            self.manualStationsTable.setRowCount(len(self._captured_stations))
            for r_idx, st in enumerate(self._captured_stations):
                st_idx = int(st.get("station_idx", r_idx + 1))
                n_corners = len(st.get("corner_indices", []))
                step_val = st.get("step_delta_mm")
                meas_val = st.get("measured_reverse_mm")
                lat_val = st.get("measured_lateral_mm")
                step_str = "" if step_val is None else f"{float(step_val):+.1f}"
                meas_str = "" if meas_val is None else f"{float(meas_val):.2f}"
                lat_str = "0.0" if lat_val is None else f"{float(lat_val):.1f}"

                ro_vals = (str(st_idx), str(n_corners))
                for c_idx, txt in enumerate(ro_vals):
                    item = QTableWidgetItem(txt)
                    item.setTextAlignment(Qt.AlignCenter)
                    item.setFlags(item.flags() & ~Qt.ItemIsEditable)
                    self.manualStationsTable.setItem(r_idx, c_idx, item)

                step_item = QTableWidgetItem(step_str)
                step_item.setTextAlignment(Qt.AlignCenter)
                step_item.setToolTip("相对于上一站的移动步长 Δd (mm，后退填正值如 +250，前进填负值如 -140)")
                self.manualStationsTable.setItem(r_idx, 2, step_item)

                m_item = QTableWidgetItem(meas_str)
                m_item.setTextAlignment(Qt.AlignCenter)
                m_item.setToolTip("该站基准角点相对探头正下方的累计实测退距 (mm，>= 0)")
                self.manualStationsTable.setItem(r_idx, 3, m_item)

                lat_item = QTableWidgetItem(lat_str)
                lat_item.setTextAlignment(Qt.AlignCenter)
                lat_item.setToolTip("可选：本站在 +Y_V (车体左侧为正) 的横向实测位移 Δy (mm)")
                self.manualStationsTable.setItem(r_idx, 4, lat_item)
        finally:
            self._syncing_station_table = False
        self._update_manual_stage_label()

    def _on_manual_station_cell_changed(self, item: QTableWidgetItem) -> None:
        if self._syncing_station_table or item.column() not in (2, 3, 4):
            return
        row = item.row()
        col = item.column()
        if not (0 <= row < len(self._captured_stations)):
            return
        st = self._captured_stations[row]
        st_idx = st.get("station_idx", row + 1)
        raw_txt = item.text().strip()

        def _restore_prev() -> None:
            self._syncing_station_table = True
            try:
                if col == 2:
                    pv = st.get("step_delta_mm")
                    item.setText("" if pv is None else f"{float(pv):+.1f}")
                elif col == 3:
                    pv = st.get("measured_reverse_mm")
                    item.setText("" if pv is None else f"{float(pv):.2f}")
                else:
                    pv = st.get("measured_lateral_mm")
                    item.setText("0.0" if pv is None else f"{float(pv):.1f}")
            finally:
                self._syncing_station_table = False

        if col == 2:  # Relative step Δd -> compute cum & cascade downstream steps
            if raw_txt == "":
                st["step_delta_mm"] = None
                self._refresh_manual_stations_table()
                self._update_controls_state()
                return
            try:
                delta = float(raw_txt)
            except ValueError:
                delta = float("nan")
            if (not math.isfinite(delta)) or abs(delta) > 10000.0:
                _restore_prev()
                msg = f"第 {st_idx} 站步长 Δd 输入无效：{raw_txt!r}"
                self.append_log("WARN", msg)
                if self.interactive_dialogs:
                    QMessageBox.warning(self, "步长输入无效", msg)
                return
            if row == 0:
                prev_cum = 0.0
            else:
                prev_v = self._captured_stations[row - 1].get("measured_reverse_mm")
                if prev_v is None:
                    _restore_prev()
                    msg = f"第 {row} 站尚无累计退距，无法按第 {st_idx} 站步长 Δd 累加，请先填写上一站或直接输入累计退距。"
                    self.append_log("WARN", msg)
                    if self.interactive_dialogs:
                        QMessageBox.warning(self, "缺少前站基准", msg)
                    return
                prev_cum = float(prev_v)

            new_cum = prev_cum + delta
            if new_cum < 0.0 or new_cum > 10000.0:
                _restore_prev()
                msg = f"第 {st_idx} 站累加退距为 {new_cum:.2f} mm，超出合法范围 [0, 10000] mm。"
                self.append_log("WARN", msg)
                if self.interactive_dialogs:
                    QMessageBox.warning(self, "累加退距超限", msg)
                return

            cascaded: list[tuple[int, float]] = [(row, new_cum)]
            running = new_cum
            for k in range(row + 1, len(self._captured_stations)):
                sk = self._captured_stations[k].get("step_delta_mm")
                if sk is None:
                    break
                running = running + float(sk)
                if running < 0.0 or running > 10000.0:
                    _restore_prev()
                    msg = f"联动更新第 {self._captured_stations[k].get('station_idx', k + 1)} 站时累计退距 {running:.2f} mm 超出 [0, 10000] mm。"
                    self.append_log("WARN", msg)
                    if self.interactive_dialogs:
                        QMessageBox.warning(self, "联动退距超限", msg)
                    return
                cascaded.append((k, running))

            st["step_delta_mm"] = float(delta)
            for k, val in cascaded:
                self._captured_stations[k]["measured_reverse_mm"] = float(val)
            self._refresh_manual_stations_table()
            self._update_controls_state()
            return

        if col == 3:  # Cumulative distance -> update own cum + adjacent step deltas
            if raw_txt == "":
                st["measured_reverse_mm"] = None
                st["step_delta_mm"] = None
                if row + 1 < len(self._captured_stations):
                    self._captured_stations[row + 1]["step_delta_mm"] = None
                self._refresh_manual_stations_table()
                self._update_controls_state()
                return
            try:
                val = float(raw_txt)
            except ValueError:
                val = float("nan")
            if (not math.isfinite(val)) or val < 0.0 or val > 10000.0:
                _restore_prev()
                msg = f"第 {st_idx} 站累计退距输入无效：{raw_txt!r}（请输入 >= 0 的毫米数值）"
                self.append_log("WARN", msg)
                if self.interactive_dialogs:
                    QMessageBox.warning(self, "累计退距输入无效", msg)
                return

            st["measured_reverse_mm"] = float(val)
            if row == 0:
                st["step_delta_mm"] = float(val)
            else:
                prev_v = self._captured_stations[row - 1].get("measured_reverse_mm")
                st["step_delta_mm"] = (
                    float(val) - float(prev_v) if prev_v is not None else None
                )
            if row + 1 < len(self._captured_stations):
                nxt = self._captured_stations[row + 1]
                if nxt.get("measured_reverse_mm") is not None:
                    nxt["step_delta_mm"] = float(nxt["measured_reverse_mm"]) - float(val)
            self._refresh_manual_stations_table()
            self._update_controls_state()
            return

        # col == 4: Optional lateral shift Δy
        if raw_txt == "":
            val = 0.0
        else:
            try:
                val = float(raw_txt)
            except ValueError:
                val = float("nan")
            if (not math.isfinite(val)) or val < -2000.0 or val > 2000.0:
                _restore_prev()
                msg = f"第 {st_idx} 站横偏 Δy 输入无效：{raw_txt!r}（请输入 [-2000, 2000] mm）"
                self.append_log("WARN", msg)
                if self.interactive_dialogs:
                    QMessageBox.warning(self, "横偏输入无效", msg)
                return
        st["measured_lateral_mm"] = float(val)
        self._syncing_station_table = True
        try:
            item.setText(f"{float(val):.1f}")
        finally:
            self._syncing_station_table = False
        self._update_manual_stage_label()
        self._update_controls_state()

    def on_capture_manual_station_clicked(self) -> None:
        if (not self._cam_connected) or self.cam_ad is None:
            self.append_log("WARN", "相机未连接，请先点击顶部“连接相机”。")
            if self.interactive_dialogs:
                QMessageBox.information(self, "相机未连接", "请先点击顶部“连接相机”后再采集当前站图像。")
            return
        raw_dist = self.manualDistInputEdit.text().strip()
        raw_lat = self.manualLatInputEdit.text().strip()
        dist_mode = self.distEntryModeCombo.currentIndex()  # 0: step Δd, 1: cumulative

        pending_lat = 0.0
        if raw_lat:
            try:
                pending_lat = float(raw_lat)
            except ValueError:
                pending_lat = float("nan")
            if (not math.isfinite(pending_lat)) or abs(pending_lat) > 2000.0:
                msg = f"横偏 Δy 输入无效：{raw_lat!r}（请输入 [-2000, 2000] mm）"
                self.append_log("WARN", msg)
                if self.interactive_dialogs:
                    QMessageBox.warning(self, "横偏输入无效", msg)
                return

        pending_step: float | None = None
        pending_cum: float | None = None
        if raw_dist:
            try:
                d_val = float(raw_dist)
            except ValueError:
                d_val = float("nan")
            if not math.isfinite(d_val):
                msg = f"移动距离输入无效：{raw_dist!r}"
                self.append_log("WARN", msg)
                if self.interactive_dialogs:
                    QMessageBox.warning(self, "距离输入无效", msg)
                return
            if not self._captured_stations:
                prev_cum: float | None = 0.0
            else:
                prev_raw = self._captured_stations[-1].get("measured_reverse_mm")
                prev_cum = float(prev_raw) if prev_raw is not None else None

            if dist_mode == 0:  # step Δd
                if prev_cum is None:
                    msg = "上一站尚未填写累计退距，请先补全上一站或将模式切换为“累计退距 (mm)”。"
                    self.append_log("WARN", msg)
                    if self.interactive_dialogs:
                        QMessageBox.warning(self, "缺少前站退距", msg)
                    return
                pending_step = float(d_val)
                pending_cum = prev_cum + pending_step
            else:  # cumulative
                pending_cum = float(d_val)
                pending_step = (pending_cum - prev_cum) if prev_cum is not None else None

            if pending_cum < 0.0 or pending_cum > 10000.0:
                msg = f"计算得到累计退距 {pending_cum:.2f} mm 超出合法范围 [0, 10000] mm。"
                self.append_log("WARN", msg)
                if self.interactive_dialogs:
                    QMessageBox.warning(self, "距离超出范围", msg)
                return

        view_mode = "depth" if self.viewModeCombo.currentIndex() == 1 else "color"
        show_overlay = self.overlayCheck.isChecked()
        next_idx = max([int(st.get("station_idx", 0)) for st in self._captured_stations], default=0) + 1
        cfg = self._build_current_calib_config()

        self.calibProgressBar.setValue(0)
        self.calibStageLabel.setText(f"当前阶段：正在采集第 {next_idx} 站 (10 帧 RGB-D)...")

        def _job(worker: _TaskWorker) -> dict[str, Any]:
            if self.guard is not None and self.guard.interlock_enabled:
                ok, _ = self.guard.check_pen_at_top_safe()
                if not ok and self.guarded_pen is not None:
                    worker.log_msg.emit("INFO", "探头未在顶部安全位，采图前先自动回顶 0.0 mm...")
                    self.guarded_pen.home_to_top(
                        speed_mm_s=cfg.retract_speed_mm_s,
                        abort_check=lambda: self._abort_event.is_set(),
                    )
            reverse_odom = 0.0
            if self.guarded_chassis is not None:
                odom = self.guarded_chassis.get_odom_state()
                if not odom.stationary:
                    worker.log_msg.emit("INFO", "底盘尚未停稳，执行刹停消振 0.4 s...")
                    odom = self.guarded_chassis.brake_and_lock(settle_s=0.4)
                reverse_odom = -float(odom.x_mm)

            def _on_frame(rgbd: AlignedRGBD, grid: np.ndarray | None, cap: int, req: int) -> None:
                worker.progress_ready.emit(
                    {
                        "task_kind": "manual_capture",
                        "station_idx": next_idx,
                        "captured": cap,
                        "required": req,
                    }
                )
                rgb, info_str, diag, hud_lines, frozen = prepare_rgbd_overlay_payload(
                    rgbd,
                    view_mode=view_mode,
                    show_overlay=show_overlay,
                    calib_data=None,
                    vision_frozen=bool(self.guard.vision_frozen) if self.guard is not None else False,
                    pre_grid=grid,
                    ref_row=cfg.ref_corner_row,
                    ref_col=cfg.ref_corner_col,
                )
                worker.frame_ready.emit(
                    rgb, f"[手动站 #{next_idx} {cap}/{req}] {info_str}", diag, hud_lines, frozen
                )

            sampled = sample_chessboard_station_10frames(
                self.cam_ad,
                cfg,
                on_frame=_on_frame,
                abort_check=lambda: self._abort_event.is_set(),
            )
            sampled["station_idx"] = next_idx
            sampled["reverse_odom_mm"] = float(reverse_odom)
            sampled["step_delta_mm"] = pending_step
            sampled["measured_reverse_mm"] = pending_cum
            sampled["measured_lateral_mm"] = float(pending_lat)
            sampled["captured_at_iso"] = datetime.now().astimezone().isoformat()
            return sampled

        self._run_in_worker("capture_station", _job, owns_camera=True)

    def on_delete_selected_station_clicked(self) -> None:
        row = self.manualStationsTable.currentRow()
        if row < 0 or row >= len(self._captured_stations):
            self.append_log("WARN", "请先在手动标定站表格中点击选中要删除的行。")
            if self.interactive_dialogs:
                QMessageBox.information(self, "未选中行", "请先点击选中表格中的站点行，再执行删除。")
            return
        removed = self._captured_stations.pop(row)
        self._refresh_manual_stations_table()
        self._update_controls_state()
        self.append_log("INFO", f"已删除手动站点 #{removed.get('station_idx')}。")

    def on_clear_manual_stations_clicked(self) -> None:
        self._captured_stations.clear()
        self._refresh_manual_stations_table()
        self._update_controls_state()
        self.append_log("INFO", "已清空手动标定站列表。")

    def save_raw_stations_file(self, path: Path) -> Path:
        if not self._captured_stations:
            raise ValueError("没有可保存的站点数据。")
        cfg = self._build_current_calib_config()
        saved = save_raw_stations_json(
            self._captured_stations,
            path,
            cfg=cfg,
            s_ground_mm=float(self.sGroundSpin.value()),
        )
        self.append_log("INFO", f"已保存 {len(self._captured_stations)} 站原始角点数据至: {saved}")
        return saved

    def on_save_raw_stations_clicked(self) -> None:
        if not self._captured_stations:
            self.append_log("WARN", "当前没有已采集的站点数据可保存。")
            return
        self.saveRawStationsBtn.setFocus()
        path, _ = QFileDialog.getSaveFileName(
            self,
            "保存原始标定站数据 JSON",
            str(DEFAULT_RAW_STATIONS_JSON),
            "JSON (*.json)",
        )
        if not path:
            return
        try:
            self.save_raw_stations_file(Path(path))
        except Exception as exc:
            self.append_log("ERROR", f"保存原始站数据失败: {exc}")
            if self.interactive_dialogs:
                QMessageBox.warning(self, "保存失败", str(exc))

    def load_raw_stations_file(self, path: Path) -> None:
        payload = load_raw_stations_json(path)
        self._captured_stations = list(payload["stations"])
        if payload.get("s_ground_mm") is not None:
            self.sGroundSpin.setValue(float(payload["s_ground_mm"]))
        cfg_dict = payload.get("cfg")
        if isinstance(cfg_dict, dict):
            if cfg_dict.get("board_thickness_mm") is not None:
                self.boardThickSpin.setValue(float(cfg_dict["board_thickness_mm"]))
            if cfg_dict.get("square_size_mm") is not None:
                self.squareSizeSpin.setValue(float(cfg_dict["square_size_mm"]))
            if cfg_dict.get("ref_corner_row") is not None:
                self.refRowSpin.setValue(int(cfg_dict["ref_corner_row"]))
            if cfg_dict.get("ref_corner_col") is not None:
                self.refColSpin.setValue(int(cfg_dict["ref_corner_col"]))
            if cfg_dict.get("ref_offset_y_mm") is not None:
                self.refOffsetYSpin.setValue(float(cfg_dict["ref_offset_y_mm"]))
        self._refresh_manual_stations_table()
        self._update_controls_state()
        self.append_log("INFO", f"已载入 {len(self._captured_stations)} 站原始数据: {path}")

    def on_load_raw_stations_clicked(self) -> None:
        path, _ = QFileDialog.getOpenFileName(
            self,
            "载入原始标定站数据 JSON",
            str(DEFAULT_RAW_STATIONS_JSON),
            "JSON (*.json)",
        )
        if not path:
            return
        try:
            self.load_raw_stations_file(Path(path))
        except Exception as exc:
            self.append_log("ERROR", f"载入原始站数据失败 ({path}): {exc}")
            if self.interactive_dialogs:
                QMessageBox.warning(self, "载入失败", str(exc))

    def on_solve_manual_calib_clicked(self) -> None:
        # Force commit if a cell editor in manualStationsTable is currently open.
        self.solveManualBtn.setFocus()
        if self._task_active:
            self.append_log("WARN", "当前有运行任务执行中，请稍后再解算。")
            return
        if len(self._captured_stations) < 2:
            msg = "请至少采集或载入 2 个不同位置的标定站，再进行解算。"
            self.append_log("WARN", msg)
            if self.interactive_dialogs:
                QMessageBox.warning(self, "站数不足", msg)
            return
        missing = [
            str(st.get("station_idx", idx + 1))
            for idx, st in enumerate(self._captured_stations)
            if st.get("measured_reverse_mm") is None
        ]
        if missing:
            msg = f"请先在表格第 {', '.join(missing)} 站的“实测退距(mm)”列填入测量值，再点击解算。"
            self.append_log("WARN", msg)
            if self.interactive_dialogs:
                QMessageBox.warning(self, "缺少实测退距", msg)
            return

        cfg = self._build_current_calib_config()
        s_ground = float(self.sGroundSpin.value())
        out_yaml = Path(self.calibOutEdit.text().strip() or str(DEFAULT_CALIB_YAML))
        try:
            res = solve_mount_a_chessboard_extrinsics(
                self._captured_stations, cfg, s_ground_mm=s_ground
            )
            yaml_saved = save_calib_yaml(res, out_yaml)
            res["saved_yaml_path"] = str(yaml_saved)
        except Exception as exc:
            self.calibStageLabel.setText(f"当前阶段：手动实测解算失败 ({exc})")
            self.append_log("ERROR", f"手动实测解算失败: {exc}")
            if self.interactive_dialogs:
                QMessageBox.warning(self, "标定解算失败", str(exc))
            return

        self.calibProgressBar.setValue(100)
        self.calibStageLabel.setText(f"当前阶段：手动实测解算完成 -> {res['saved_yaml_path']}")
        self._populate_calib_diagnostics(res)
        self.calibLoadEdit.setText(res["saved_yaml_path"])
        self._apply_loaded_calib(res)
        self.append_log(
            "CALIB",
            f"手动实测解算完成！mode={res.get('distance_source_mode')}, "
            f"opt_scale={res.get('optical_scale_vs_measured', 1.0):.4f}, "
            f"3D RMS={res['residual_rms_3d_mm']:.2f} mm, yaw_drift={res['max_yaw_drift_deg']:.3f} deg",
        )
        if res.get("scale_consistency_warning") and self.interactive_dialogs:
            QMessageBox.warning(
                self,
                "尺度一致性提醒",
                f"视觉运动比例与实测退距偏差超过 15% (optical_scale_vs_measured={res.get('optical_scale_vs_measured', 1.0):.4f})，请核对毫米单位及各站编号！",
            )

    def on_start_auto_calib_clicked(self) -> None:
        if (
            (not self._hw_connected)
            or (not self._cam_connected)
            or self.guard is None
            or self.guarded_chassis is None
            or self.guarded_pen is None
            or self.cam_ad is None
        ):
            msg = "半自动 3 站标定需同时连接底盘/Z轴与相机（请确保顶部两个连接均已打开）。"
            self.append_log("WARN", msg)
            if self.interactive_dialogs:
                QMessageBox.warning(self, "设备未完整连接", msg)
            return
        s_ground = float(self.sGroundSpin.value())
        board_thick = float(self.boardThickSpin.value())
        steps = (
            float(self.step1Spin.value()),
            float(self.step2Spin.value()),
            float(self.step3Spin.value()),
        )
        rev_speed = float(self.revSpeedSpin.value())
        settle_s = float(self.settleSpin.value())
        ask_ruler = self.askRulerCheck.isChecked()
        out_yaml = Path(self.calibOutEdit.text().strip() or str(DEFAULT_CALIB_YAML))
        view_mode = "depth" if self.viewModeCombo.currentIndex() == 1 else "color"
        show_overlay = self.overlayCheck.isChecked()

        cfg = MountAChessboardCalibConfig(
            square_size_mm=float(self.squareSizeSpin.value()),
            ref_corner_row=int(self.refRowSpin.value()),
            ref_corner_col=int(self.refColSpin.value()),
            ref_offset_y_mm=float(self.refOffsetYSpin.value()),
            board_thickness_mm=board_thick,
            reverse_speed_mm_s=rev_speed,
            station_steps_mm=steps,
            settle_s=settle_s,
        )
        self.calibProgressBar.setValue(0)
        self.calibStageLabel.setText("当前阶段：确认顶零位并准备倒车采样...")

        def _job(worker: _TaskWorker) -> dict[str, Any]:
            if self.guard.interlock_enabled:
                ok, _ = self.guard.check_pen_at_top_safe()
                if not ok:
                    worker.log_msg.emit("INFO", "探头未在顶部安全位，正在自动回顶 0.0 mm...")
                    self.guarded_pen.home_to_top(
                        speed_mm_s=cfg.retract_speed_mm_s,
                        abort_check=lambda: self._abort_event.is_set(),
                    )

            wf = SemiAutoCalibrationWorkflow(
                chassis=self.guarded_chassis,
                pen=self.guarded_pen,
                camera=self.cam_ad,
                guard=self.guard,
                cfg=cfg,
                step_hook=self._step_hook,
            )

            def _input_fn(_prompt: str) -> str:
                if not ask_ruler:
                    return ""
                st = self.guarded_chassis.get_odom_state()
                self._ruler_event.clear()
                worker.ruler_prompt_requested.emit(-float(st.x_mm))
                self._wait_event_with_abort(self._ruler_event)
                return self._ruler_reply

            def _on_progress(p: dict[str, Any]) -> None:
                worker.progress_ready.emit({"task_kind": "calib", **p})

            def _on_frame(rgbd: AlignedRGBD, grid: np.ndarray | None, cap: int, req: int) -> None:
                rgb, info_str, diag, hud_lines, frozen = prepare_rgbd_overlay_payload(
                    rgbd,
                    view_mode=view_mode,
                    show_overlay=show_overlay,
                    calib_data=None,
                    vision_frozen=bool(self.guard.vision_frozen),
                    pre_grid=grid,
                )
                worker.frame_ready.emit(rgb, f"[采样 {cap}/{req}] {info_str}", diag, hud_lines, frozen)

            stations = wf.run_auto_reverse_sampling(
                input_fn=_input_fn,
                on_progress=_on_progress,
                on_frame=_on_frame,
                abort_check=lambda: self._abort_event.is_set(),
            )
            res = solve_mount_a_chessboard_extrinsics(stations, cfg, s_ground_mm=s_ground)
            yaml_saved = save_calib_yaml(res, out_yaml)
            res["saved_yaml_path"] = str(yaml_saved)
            res["_raw_stations"] = stations
            return res

        self._run_in_worker("auto_calib", _job, owns_camera=True)

    # ------------------------------------------------------------------
    # Tab 2 Actions (Function 4)
    # ------------------------------------------------------------------

    def _on_browse_calib_load(self) -> None:
        path, _ = QFileDialog.getOpenFileName(
            self,
            "打开 calib_mount_a.yaml",
            self.calibLoadEdit.text() or str(DEFAULT_CALIB_YAML),
            "YAML (*.yaml *.yml)",
        )
        if path:
            self.calibLoadEdit.setText(path)
            self.load_calib_file(Path(path))

    def on_load_calib_clicked(self) -> None:
        path = Path(self.calibLoadEdit.text().strip())
        if not path.is_file():
            self.append_log("WARN", f"未找到标定文件：{path}")
            if self.interactive_dialogs:
                QMessageBox.warning(self, "文件不存在", f"未找到标定文件：{path}")
            return
        self.load_calib_file(path)

    def load_calib_file(self, path: Path) -> None:
        try:
            data = load_calib_yaml(path)
        except Exception as exc:
            self.append_log("ERROR", f"加载外参 YAML 失败 ({path}): {exc}")
            if self.interactive_dialogs:
                QMessageBox.warning(self, "加载外参失败", str(exc))
            return
        self._apply_loaded_calib(data)
        self._populate_calib_diagnostics(data)
        self.append_log("INFO", f"已加载外参 YAML: {path}")

    def _apply_loaded_calib(self, data: dict[str, Any]) -> None:
        self._calib_data = dict(data)
        euler = data.get("mount_euler_deg", {})
        pitch_v = float(euler.get("pitch_down_deg", euler.get("pitch_deg", 0.0)))
        slip = float(data.get("odom_slip_scale", 1.0))
        slip_src = str(data.get("odom_slip_scale_source", ""))
        self.calibSummaryLabel.setText(
            f"已加载：s_ground={data.get('s_ground_mm', '--')} mm | "
            f"slip_scale={slip:.4f} | "
            f"board_thick={data.get('board_thickness_mm', 0.0):.2f} mm | "
            f"俯仰 Pitch={pitch_v:.2f}°"
        )
        if slip_src in ("odom_vs_optical_regression", "odom_vs_optical_inverted_sign") and 0.5 <= slip <= 2.0:
            self.chassisDistScaleSpin.setValue(slip)
        else:
            self.chassisDistScaleSpin.setValue(1.0)
            if (not (0.5 <= slip <= 2.0)) or slip_src == "default_manual_odom_inconsistent":
                self.append_log(
                    "WARN",
                    f"标定文件里程比例 {slip:.4f} (来源={slip_src or 'legacy'}) 异常或含中途里程清零，已维持底盘定距比例 1.000。",
                )
        if data.get("odom_polarity_inverted"):
            self.append_log(
                "WARN",
                "检测到标定过程中里程计符号与光学前向相反！请在对位前于“方向”下拉中核对“车头反向 (-Vx 朝板)”或“仅里程反号”。",
            )
        if self._selected_target is not None:
            with self._preview_lock:
                rgbd = self._latest_preview_rgbd
                grid = self._latest_preview_grid.copy() if self._latest_preview_grid is not None else None
            if self._selected_target.get("kind") == "corner":
                self._set_corner_target(
                    int(self._selected_target["row"]),
                    int(self._selected_target["col"]),
                    rgbd=rgbd,
                    grid=grid,
                    refresh_preview=True,
                )
            elif self._selected_target.get("kind") == "pixel":
                self._set_pixel_target(
                    float(self._selected_target["u"]),
                    float(self._selected_target["v"]),
                    rgbd=rgbd,
                    refresh_preview=True,
                )

    def _populate_calib_diagnostics(self, res: dict[str, Any]) -> None:
        yaw_warn = bool(res.get("yaw_drift_warning", False))
        yaw_deg = float(res.get("max_yaw_drift_deg", 0.0))
        scale_warn = bool(res.get("scale_consistency_warning", False))
        opt_scale = float(res.get("optical_scale_vs_measured", 1.0))
        warns: list[str] = []
        if yaw_warn:
            warns.append(f"倒车跑偏超限：max_yaw_drift_deg = {yaw_deg:.3f}° > 1.000°，建议检查履带跑偏后重采")
        if scale_warn:
            warns.append(
                f"实测退距与相机尺度偏差较大：optical_scale_vs_measured = {opt_scale:.4f} (请核对 mm 单位及各站前后顺序)"
            )
        if warns:
            self.yawWarnBanner.setText("警告：" + "；".join(warns) + "。")
            self.yawWarnBanner.setVisible(True)
        else:
            self.yawWarnBanner.setVisible(False)

        euler = res.get("mount_euler_deg", {})
        so3 = res.get("so3_check", {})
        pitch_v = float(euler.get("pitch_down_deg", euler.get("pitch_deg", 0.0)))
        mode_str = "手动实测" if res.get("distance_source_mode") == "measured_per_station" else "里程+d1"
        self.calibMetricsLabel.setText(
            f"方式：{mode_str}  |  Pitch={pitch_v:.2f}° | Yaw={euler.get('yaw_deg', 0.0):.2f}° | Roll={euler.get('roll_deg', 0.0):.2f}°   "
            f"|  det(R)={so3.get('det', 1.0):.6f}  |  slip_scale={res.get('odom_slip_scale', 1.0):.4f}  |  opt_scale={opt_scale:.4f}\n"
            f"平面拟合 RMS={res.get('plane_rms_mm', 0.0):.3f} mm  |  "
            f"3D 残差 RMS={res.get('residual_rms_3d_mm', 0.0):.3f} mm  Max={res.get('residual_max_3d_mm', 0.0):.3f} mm  |  "
            f"横边最大偏航漂移={yaw_deg:.3f}°"
        )

        T = np.asarray(res.get("T_C2V", np.eye(4)), dtype=np.float64)
        rows_txt = ["T_C2V (相机 {C} → 探头落点 {V}, mm):"]
        for r in range(4):
            rows_txt.append(f"[{T[r, 0]:8.4f} {T[r, 1]:8.4f} {T[r, 2]:8.4f} | {T[r, 3]:7.2f}]")
        self.tMatrixText.setPlainText("\n".join(rows_txt))

        summaries = res.get("per_station_summary", [])
        self.stationTable.setRowCount(len(summaries))
        for r_idx, st in enumerate(summaries):
            vals = [
                str(st.get("station_idx", "")),
                f"{st.get('reverse_odom_mm', 0.0):.2f}",
                f"{st.get('effective_x_mm', 0.0):.2f}",
                str(st.get("valid_corners", st.get("num_valid_corners", ""))),
                f"{st.get('row0_3d_dist_mm', 0.0):.2f}" if st.get("row0_3d_dist_mm") is not None else "--",
                f"{st.get('col0_3d_dist_mm', 0.0):.2f}" if st.get("col0_3d_dist_mm") is not None else "--",
                f"{st.get('rms_3d_mm', 0.0):.3f}",
                f"{st.get('max_3d_mm', 0.0):.3f}",
            ]
            for c_idx, txt in enumerate(vals):
                item = QTableWidgetItem(txt)
                item.setTextAlignment(Qt.AlignCenter)
                self.stationTable.setItem(r_idx, c_idx, item)

    def _on_pen_mode_changed(self, idx: int) -> None:
        if idx == 0:  # verify
            self.targetDepthSpin.setRange(-50.0, -0.5)
            if self.targetDepthSpin.value() >= 0.0:
                self.targetDepthSpin.setValue(-2.0)
        else:  # work
            self.targetDepthSpin.setRange(0.5, 150.0)
            if self.targetDepthSpin.value() <= 0.0:
                self.targetDepthSpin.setValue(20.0)

    def on_start_visual_pen_clicked(self) -> None:
        if (
            (not self._hw_connected)
            or (not self._cam_connected)
            or self.guard is None
            or self.guarded_chassis is None
            or self.guarded_pen is None
            or self.cam_ad is None
        ):
            msg = "自动对位贯入需同时连接底盘/Z轴与相机（请确保顶部两个连接均已打开）。"
            self.append_log("WARN", msg)
            if self.interactive_dialogs:
                QMessageBox.warning(self, "设备未完整连接", msg)
            return
        if self._calib_data is None:
            cand = Path(self.calibLoadEdit.text().strip())
            if cand.is_file():
                self.load_calib_file(cand)
            else:
                self.append_log("WARN", "请先运行标定试验或加载有效的 calib_mount_a.yaml。")
                if self.interactive_dialogs:
                    QMessageBox.warning(self, "未加载外参", "请先运行标定试验或加载有效的 calib_mount_a.yaml。")
                return

        mode = "verify" if self.penModeCombo.currentIndex() == 0 else "work"
        depth_mm = float(self.targetDepthSpin.value())
        cfg = VisualPenetrationConfig(mode=mode, target_depth_mm=depth_mm)
        cfg.validate()
        calib_snapshot = dict(self._calib_data)
        view_mode = "depth" if self.viewModeCombo.currentIndex() == 1 else "color"
        show_overlay = self.overlayCheck.isChecked()
        s_ground = float(calib_snapshot["s_ground_mm"])

        # Prepare mock chassis starting offset when running in GUI Mock mode from origin
        if self._is_mock and isinstance(self.chassis_backend, MockChassisBridge):
            with self.chassis_backend._lock:
                if abs(self.chassis_backend.true_x_mm) < 10.0:
                    self.chassis_backend.true_x_mm = -280.0
                    self.chassis_backend.true_y_mm = 15.0
                    self.chassis_backend.true_yaw_rad = 0.015
            slip = float(calib_snapshot.get("odom_slip_scale", 1.0))
            self.chassis_backend.true_odom_scale = slip if 0.5 <= slip <= 2.0 else 1.0
            self.chassis_backend.reported_odom_scale = 1.0
            self.chassis_backend.zero_odom()
        elif isinstance(self.chassis_backend, ChassisBridge):
            self.chassis_backend.odometry_scale = 1.0
        self._apply_chassis_linear_calibration()

        def _job(worker: _TaskWorker) -> dict[str, Any]:
            wf = VisualGuidedPenetrationWorkflow(
                calib_data=calib_snapshot,
                chassis=self.guarded_chassis,
                pen=self.guarded_pen,
                camera=self.cam_ad,
                guard=self.guard,
                cfg=cfg,
                step_hook=self._step_hook,
            )

            def _hover_confirm(z_hover: float) -> None:
                self._hover_event.clear()
                worker.hover_wait_started.emit(float(z_hover), float(s_ground - z_hover))
                self._wait_event_with_abort(self._hover_event)

            def _on_sample(ctx: dict[str, Any]) -> dict[str, Any]:
                worker.log_msg.emit(
                    "SAMPLE",
                    f"工作模式到位采样回调触发: actual_z={ctx['actual_z_mm']:.2f} mm, target_depth={ctx['target_depth_mm']:.2f} mm",
                )
                return {"sampled": True, **ctx}

            def _on_progress(p: dict[str, Any]) -> None:
                worker.progress_ready.emit({"task_kind": "pen", **p})

            last_emit_t = [0.0]

            def _on_frame(rgbd: AlignedRGBD, uv: Any, est: dict[str, Any]) -> None:
                now = time.monotonic()
                if (now - last_emit_t[0]) < 0.20 and est.get("accepted"):
                    return
                last_emit_t[0] = now
                rgb, info_str, diag, hud_lines, frozen = prepare_rgbd_overlay_payload(
                    rgbd,
                    view_mode=view_mode,
                    show_overlay=show_overlay,
                    calib_data=calib_snapshot,
                    vision_frozen=bool(self.guard.vision_frozen),
                    pre_uv=uv,
                    overlay_est=est,
                )
                worker.frame_ready.emit(rgb, info_str, diag, hud_lines, frozen)

            res = wf.run(
                hover_confirm_fn=_hover_confirm,
                on_sample_callback=_on_sample if mode == "work" else None,
                on_progress=_on_progress,
                on_frame=_on_frame,
                abort_check=lambda: self._abort_event.is_set(),
            )
            DEFAULT_WORK_LOG_JSON.parent.mkdir(parents=True, exist_ok=True)
            DEFAULT_WORK_LOG_JSON.write_text(
                json.dumps(res, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
            )
            return res

        self._run_in_worker("visual_pen", _job, owns_camera=True)

    def _chassis_dir_signs(self) -> tuple[float, float]:
        idx = int(self.chassisDirModeCombo.currentIndex())
        if idx == 1:  # 车头反向 (-Vx 朝板)
            return -1.0, -1.0
        if idx == 2:  # 仅里程反号 (+Vx 朝板)
            return 1.0, -1.0
        return 1.0, 1.0

    def _apply_chassis_linear_calibration(self) -> None:
        if self.chassis_ad is None:
            return
        cmd_s, odom_s = self._chassis_dir_signs()
        scale = float(self.chassisDistScaleSpin.value())
        self.chassis_ad.configure_linear_calibration(
            cmd_vx_sign=cmd_s,
            odom_vx_sign=odom_s,
            distance_scale=scale,
        )

    def _on_chassis_cal_settings_changed(self, *_args: Any) -> None:
        self._apply_chassis_linear_calibration()
        if self._hw_connected and self.chassis_ad is not None:
            cmd_s, odom_s = self._chassis_dir_signs()
            scale = float(self.chassisDistScaleSpin.value())
            self.append_log(
                "CHASSIS",
                f"更新底盘定距标定：cmd_sign={cmd_s:+.0f}, odom_sign={odom_s:+.0f}, scale={scale:.3f}",
            )

    def _get_active_board_snapshot(self) -> tuple[AlignedRGBD | None, dict[str, Any] | None]:
        """Return latest live chessboard snapshot, falling back to Step-1 locked board if needed."""
        with self._preview_lock:
            rgbd = self._latest_preview_rgbd
            grid = self._latest_preview_grid.copy() if self._latest_preview_grid is not None else None
        if rgbd is not None and grid is not None and grid.shape == (8, 11, 2):
            return rgbd, {
                "detected": True,
                "pattern_rows": int(grid.shape[0]),
                "pattern_cols": int(grid.shape[1]),
                "grid": grid,
            }
        if self._recognized_board is not None:
            rec_rgbd = self._recognized_board.get("rgbd")
            rec_det = self._recognized_board.get("detection")
            if rec_rgbd is not None and rec_det is not None:
                return rec_rgbd, rec_det
        return rgbd, None

    @Slot(bool)
    def _on_corner_idx_toggled(self, _checked: bool) -> None:
        if self._cam_connected and (not self._task_active):
            self.capture_preview_once()

    @Slot(float)
    def _on_target_speed_changed(self, speed_val: float) -> None:
        if self._last_target_xyz is not None and self._last_target_xyz.get("valid"):
            dx_mm = float(self._last_target_xyz["chassis_displacement_mm"])
            updated = dict(self._last_target_xyz)
            updated["estimated_time_s"] = abs(dx_mm) / max(abs(float(speed_val)), 1.0)
            self._last_target_xyz = updated
            self.targetXyzResultLbl.setText(self._format_target_xyz_result(updated))

    @Slot(int)
    def _on_xyz_source_changed(self, _idx: int) -> None:
        if self._calib_data is not None and self._selected_target is not None:
            self.on_compute_target_xyz_clicked()

    def _format_target_xyz_result(self, xyz_res: dict[str, Any]) -> str:
        cam_x, cam_y, cam_z = xyz_res["camera_xyz_mm"]
        vx, vy, vz = xyz_res["vehicle_xyz_mm"]
        src_lbl = "射线交板面" if xyz_res.get("xyz_source") == "ray_plane" else "RGB-D 3D"
        drop_ref = xyz_res.get("probe_drop_ref_mm")
        drop_txt = f", 参考下探 {drop_ref:.1f} mm" if drop_ref is not None else ""
        zdev = xyz_res.get("z_dev_mm")
        zdev_txt = (
            f" · RGB-D Z偏差 {float(zdev):+.1f} mm"
            + (" ⚠异常" if xyz_res.get("occlusion_warning") else "")
            if zdev is not None
            else ""
        )
        est_s = float(xyz_res.get("estimated_time_s") or 0.0)
        return (
            f"步骤3 [{src_lbl}] 相机系 {{C}}: X={cam_x:+.1f}, Y={cam_y:+.1f}, Z={cam_z:+.1f} mm\n"
            f"探头系 {{V}} 相对位: ΔX={vx:+.1f}, ΔY={vy:+.1f}, ΔZ={vz:+.1f} mm{drop_txt}{zdev_txt}\n"
            f"底盘纵向指令: {xyz_res.get('direction_label')} {float(xyz_res['chassis_displacement_mm']):+.1f} mm"
            f"（仅行进方向 wz=0，预计 {est_s:.1f} s）"
        )

    def _compute_and_display_target_xyz(
        self,
        u: float,
        v: float,
        *,
        rgbd: AlignedRGBD | None,
        target_lbl: str,
        log_prefix: str | None = None,
    ) -> dict[str, Any] | None:
        if self._calib_data is None or rgbd is None:
            return None
        xyz_source = "ray_plane" if self.targetXyzSourceCombo.currentIndex() == 0 else "rgbd_3d"
        xyz_res = compute_target_xyz_and_chassis_displacement(
            u,
            v,
            rgbd,
            self._calib_data,
            xyz_source=xyz_source,
            use_board_plane=True,
            chassis_speed_mm_s=float(self.targetMoveSpeedSpin.value()),
            pos_tol_mm=2.0,
        )
        if not xyz_res["valid"]:
            self._last_target_xyz = None
            self.targetXyzResultLbl.setText(
                f"步骤3 解算失败 ({xyz_source})：{xyz_res.get('reason')}"
            )
            return xyz_res

        self._last_target_xyz = dict(xyz_res)
        dx = float(xyz_res["chassis_displacement_mm"])
        dy = float(xyz_res["lateral_residual_mm"])
        dz = float(xyz_res.get("dz_mm") or 0.0)
        self.targetMoveDxSpin.setValue(dx)
        self.targetXyzResultLbl.setText(self._format_target_xyz_result(xyz_res))
        if log_prefix:
            cx, cy, cz = xyz_res["camera_xyz_mm"]
            self.append_log(
                "TARGET_X",
                f"{log_prefix} {target_lbl} [{xyz_source}]: px=({u:.1f},{v:.1f}), "
                f"C=({cx:+.1f},{cy:+.1f},{cz:+.1f}), V=(dx={dx:+.1f},dy={dy:+.1f},dz={dz:+.1f}) mm",
            )
        return xyz_res

    def on_detect_board_clicked(self) -> None:
        if (not self._cam_connected) or self.cam_ad is None:
            self.append_log("WARN", "步骤1 识别标定板需先点击顶部“连接相机”。")
            return
        if self._task_active:
            self.append_log("WARN", "当前有任务正在执行，请待结束后再识别标定板。")
            return
        try:
            with self._cam_lock:
                rgbd = self.cam_ad.get_aligned_rgbd(timeout_ms=300)
        except Exception as exc:
            self.append_log("ERROR", f"步骤1 获取相机帧失败: {exc}")
            return

        calib_snap = dict(self._calib_data) if self._calib_data is not None else None
        det = detect_calibration_board_in_frame(rgbd, calib_data=calib_snap)
        if not det["detected"]:
            self._recognized_board = None
            self.boardDetectStatusLbl.setText(
                "步骤1 未检出 GP290 11×8 标定板，请调整位置或光照后重试"
            )
            self._render_frame_to_canvas(rgbd)
            self.append_log("WARN", "步骤1 识别标定板失败：未检出完整 11×8 角点。")
            return

        self._recognized_board = {"rgbd": rgbd, "detection": det}
        depth_txt = f"{det['center_depth_mm']:.1f} mm" if det.get("center_depth_mm") is not None else "无效"
        x_rng = det.get("board_x_range_v_mm")
        rng_txt = f" · 视野X=[{x_rng[0]:+.0f}, {x_rng[1]:+.0f}] mm" if x_rng else ""
        self.boardDetectStatusLbl.setText(
            f"步骤1 已识别：GP290 {det['pattern_cols']}×{det['pattern_rows']} ({det['corner_count']}角点) · "
            f"中心深度={depth_txt}{rng_txt}"
        )
        self.append_log(
            "BOARD_DETECT",
            f"步骤1 识别成功：帧 #{det['frame_number']}，{det['corner_count']} 角点，"
            f"中心像素=({det['center_uv'][0]:.1f},{det['center_uv'][1]:.1f})，深度={depth_txt}{rng_txt}",
        )
        self._render_frame_to_canvas(rgbd, pre_grid=det["grid"])

        if self._selected_target is not None:
            if self._selected_target.get("kind") == "corner":
                self._set_corner_target(
                    int(self._selected_target["row"]),
                    int(self._selected_target["col"]),
                    rgbd=rgbd,
                    grid=det["grid"],
                    refresh_preview=False,
                    log_prefix="步骤1 刷新目标",
                )
            elif self._selected_target.get("kind") == "pixel":
                self._set_pixel_target(
                    float(self._selected_target["u"]),
                    float(self._selected_target["v"]),
                    rgbd=rgbd,
                    refresh_preview=False,
                )

    @Slot(float, float)
    def _on_canvas_clicked(self, u: float, v: float) -> None:
        if not self._cam_connected:
            return
        rgbd, det = self._get_active_board_snapshot()
        picked = select_board_target(
            det,
            kind="pixel",
            u=float(u),
            v=float(v),
            snap_corner=self.targetSnapCornerCheck.isChecked(),
            snap_radius_px=25.0,
        )
        if picked.get("valid") and picked.get("kind") == "corner":
            self._set_corner_target(
                int(picked["row"]),
                int(picked["col"]),
                rgbd=rgbd,
                grid=det["grid"] if det is not None else None,
                refresh_preview=True,
                log_prefix="步骤2 画面点击吸附角点",
            )
            return
        self._set_pixel_target(
            float(u),
            float(v),
            rgbd=rgbd,
            on_board=bool(picked.get("on_board", False)),
            refresh_preview=True,
        )

    def on_pick_corner_target_clicked(self) -> None:
        r_i = int(self.targetRowSpin.value())
        c_i = int(self.targetColSpin.value())
        rgbd, det = self._get_active_board_snapshot()
        grid = det.get("grid") if det is not None else None
        self._set_corner_target(
            r_i,
            c_i,
            rgbd=rgbd,
            grid=grid,
            refresh_preview=self._cam_connected,
            log_prefix="步骤2 指定角点目标",
        )

    def on_clear_target_clicked(self) -> None:
        self._selected_target = None
        self._last_target_xyz = None
        self.selectedTargetInfoLbl.setText(
            "步骤2 当前选点：未选点（请在右侧图像点击标定板或点击“2. 选中该角点”）"
        )
        self.targetXyzResultLbl.setText(
            "步骤3：待解算（选中目标并加载外参 YAML 后自动/手动计算相机系与探头系 XYZ 及底盘纵向位移）"
        )
        self.targetMoveProgressBar.setValue(0)
        self.targetMoveStatusLbl.setText("步骤4：待命（仅控制底盘前后位移，不动 Z 轴）")
        if self._cam_connected and (not self._task_active):
            self.capture_preview_once()
        self.append_log("INFO", "已清除目标选点。")

    def _set_corner_target(
        self,
        row: int,
        col: int,
        *,
        rgbd: AlignedRGBD | None,
        grid: np.ndarray | None,
        refresh_preview: bool = False,
        log_prefix: str = "步骤2 选中角点",
    ) -> None:
        r_i = max(0, min(7, int(row)))
        c_i = max(0, min(10, int(col)))
        self.targetRowSpin.blockSignals(True)
        self.targetColSpin.blockSignals(True)
        self.targetRowSpin.setValue(r_i)
        self.targetColSpin.setValue(c_i)
        self.targetRowSpin.blockSignals(False)
        self.targetColSpin.blockSignals(False)

        self._selected_target = {"kind": "corner", "row": r_i, "col": c_i}
        lbl = f"C{c_i}(r{r_i},c{c_i})" if r_i == 0 else f"角点(r{r_i},c{c_i})"

        if grid is None or grid.shape != (8, 11, 2) or rgbd is None:
            self._last_target_xyz = None
            self.selectedTargetInfoLbl.setText(
                f"步骤2 当前选点：{lbl}（请先连相机并点击“1. 识别标定板”，或手填“前移 dx”）"
            )
            self.targetXyzResultLbl.setText("步骤3：缺少标定板识别角点图像，暂未解算 XYZ。")
        elif self._calib_data is None:
            self._last_target_xyz = None
            tu, tv = float(grid[r_i, c_i, 0]), float(grid[r_i, c_i, 1])
            self.selectedTargetInfoLbl.setText(
                f"步骤2 当前选点：{lbl} · 像素=({tu:.1f}, {tv:.1f}) · 在板内（尚未加载外参 YAML）"
            )
            self.targetXyzResultLbl.setText("步骤3：已定位角点像素，请先在上方加载 calib_mount_a.yaml 再算 XYZ。")
        else:
            tu, tv = float(grid[r_i, c_i, 0]), float(grid[r_i, c_i, 1])
            xyz_res = self._compute_and_display_target_xyz(
                tu, tv, rgbd=rgbd, target_lbl=lbl, log_prefix=log_prefix
            )
            if xyz_res is not None and xyz_res["valid"]:
                dx = float(xyz_res["dx_mm"])
                dy = float(xyz_res["dy_mm"])
                warn_txt = " · 深度异常！" if xyz_res.get("occlusion_warning") else ""
                self.selectedTargetInfoLbl.setText(
                    f"步骤2 当前选点：{lbl} · px=({tu:.1f},{tv:.1f}) · 在板内 · "
                    f"需前移 dx={dx:+.1f} mm（参考 dy={dy:+.1f} mm{warn_txt}）"
                )
            else:
                reason = xyz_res.get("reason") if xyz_res is not None else "unknown"
                self.selectedTargetInfoLbl.setText(
                    f"步骤2 当前选点：{lbl} · XYZ/射线解算失败 ({reason})"
                )

        if refresh_preview and self._cam_connected and (not self._task_active):
            self.capture_preview_once()

    def _set_pixel_target(
        self,
        u: float,
        v: float,
        *,
        rgbd: AlignedRGBD | None,
        on_board: bool | None = None,
        refresh_preview: bool = False,
    ) -> None:
        self._selected_target = {"kind": "pixel", "u": float(u), "v": float(v)}
        board_hint = "（板面内）" if on_board is True else ("（板外边缘）" if on_board is False else "")
        if self._calib_data is None or rgbd is None:
            self._last_target_xyz = None
            self.selectedTargetInfoLbl.setText(
                f"步骤2 当前选点：像素({u:.1f}, {v:.1f}){board_hint}（尚未加载标定 YAML，可手填“前移 dx”）"
            )
            if self._calib_data is None:
                self.targetXyzResultLbl.setText("步骤3：请先加载 calib_mount_a.yaml 外参后再算 XYZ。")
        else:
            xyz_res = self._compute_and_display_target_xyz(
                u,
                v,
                rgbd=rgbd,
                target_lbl=f"像素({u:.1f},{v:.1f})",
                log_prefix="步骤2 画面像素选点",
            )
            if xyz_res is not None and xyz_res["valid"]:
                dx = float(xyz_res["dx_mm"])
                dy = float(xyz_res["dy_mm"])
                warn_txt = " · 深度异常！" if xyz_res.get("occlusion_warning") else ""
                self.selectedTargetInfoLbl.setText(
                    f"步骤2 当前选点：像素({u:.1f},{v:.1f}){board_hint} · "
                    f"需前移 dx={dx:+.1f} mm（参考 dy={dy:+.1f} mm{warn_txt}）"
                )
            else:
                reason = xyz_res.get("reason") if xyz_res is not None else "unknown"
                self.selectedTargetInfoLbl.setText(
                    f"步骤2 当前选点：像素({u:.1f}, {v:.1f}){board_hint} · 解算失败 ({reason})"
                )
        if refresh_preview and self._cam_connected and (not self._task_active):
            self.capture_preview_once()

    def on_compute_target_xyz_clicked(self) -> None:
        if self._calib_data is None:
            cand = Path(self.calibLoadEdit.text().strip())
            if cand.is_file():
                self.load_calib_file(cand)
            else:
                msg = "步骤3 计算 XYZ 需先加载有效的 calib_mount_a.yaml。"
                self.append_log("WARN", msg)
                if self.interactive_dialogs:
                    QMessageBox.warning(self, "未加载外参", msg)
                return

        rgbd, det = self._get_active_board_snapshot()
        if rgbd is None:
            msg = "步骤3 暂无相机图像，请先连接相机并点击“1. 识别标定板”。"
            self.append_log("WARN", msg)
            if self.interactive_dialogs:
                QMessageBox.warning(self, "暂无图像", msg)
            return

        if self._selected_target is None:
            self._set_corner_target(
                int(self.targetRowSpin.value()),
                int(self.targetColSpin.value()),
                rgbd=rgbd,
                grid=det.get("grid") if det is not None else None,
                refresh_preview=False,
                log_prefix="步骤3 默认选中角点并算 XYZ",
            )
            return

        sel = dict(self._selected_target)
        if sel.get("kind") == "corner":
            picked = select_board_target(
                det, kind="corner", row=int(sel["row"]), col=int(sel["col"])
            )
            if not picked["valid"]:
                self.targetXyzResultLbl.setText(
                    f"步骤3 无法重算角点：请先点击“1. 识别标定板” ({picked.get('reason')})"
                )
                return
            tu, tv = float(picked["u"]), float(picked["v"])
            lbl = str(picked["label"])
        else:
            tu, tv = float(sel["u"]), float(sel["v"])
            lbl = f"像素({tu:.1f},{tv:.1f})"

        xyz_res = self._compute_and_display_target_xyz(
            tu, tv, rgbd=rgbd, target_lbl=lbl, log_prefix="步骤3 重算 XYZ"
        )
        if xyz_res is not None and xyz_res["valid"]:
            self.selectedTargetInfoLbl.setText(
                f"步骤2 当前选点：{lbl} · px=({tu:.1f},{tv:.1f}) · 需前移 dx={float(xyz_res['dx_mm']):+.1f} mm"
                f"（参考 dy={float(xyz_res['dy_mm']):+.1f} mm）"
            )

    def _on_stop_target_x_move(self) -> None:
        if self._task_active:
            self._abort_event.set()
        if self.guarded_chassis is not None:
            try:
                self.guarded_chassis.brake_and_lock(settle_s=0.0)
            except Exception:
                if self.chassis_backend is not None:
                    self.chassis_backend.stop()
        self.targetMoveStatusLbl.setText("步骤4 已手动刹停锁定。")
        self.append_log("CHASSIS", "目标定位运动已手动刹停锁定。")

    def on_move_to_target_x_clicked(self) -> None:
        if (not self._hw_connected) or self.guarded_chassis is None:
            msg = "底盘尚未连接，请先点击顶部“连接底盘/Z轴”。"
            self.append_log("WARN", msg)
            if self.interactive_dialogs:
                QMessageBox.warning(self, "底盘未连接", msg)
            return
        if self._calib_data is None:
            cand = Path(self.calibLoadEdit.text().strip())
            if cand.is_file():
                self.load_calib_file(cand)
            else:
                self.append_log("WARN", "请先加载有效的 calib_mount_a.yaml 再执行目标对位。")
                if self.interactive_dialogs:
                    QMessageBox.warning(self, "未加载外参", "请先运行标定试验或加载有效的 calib_mount_a.yaml。")
                return

        exec_mode = "distance_only" if self.targetMoveModeCombo.currentIndex() == 0 else "visual_x_closed_loop"
        if exec_mode == "visual_x_closed_loop" and ((not self._cam_connected) or self.cam_ad is None):
            msg = "“视觉X闭环+盲区定距”模式需先点击顶部“连接相机”，或切换为“单次定距前移”。"
            self.append_log("WARN", msg)
            if self.interactive_dialogs:
                QMessageBox.warning(self, "相机未连接", msg)
            return
        sel = dict(self._selected_target) if self._selected_target is not None else None
        corner_rc: tuple[int, int] | None = None
        if sel is not None and sel.get("kind") == "corner":
            corner_rc = (int(sel["row"]), int(sel["col"]))
        if exec_mode == "visual_x_closed_loop" and corner_rc is None:
            msg = "“视觉X闭环+盲区定距”模式需要追踪棋盘格角点，请先开启吸附并点击角点或点“2. 选中该角点”，或切换为“单次定距前移”。"
            self.append_log("WARN", msg)
            if self.interactive_dialogs:
                QMessageBox.warning(self, "需要角点目标", msg)
            return

        dx_val = float(self.targetMoveDxSpin.value())
        speed_val = float(self.targetMoveSpeedSpin.value())
        cfg = LongitudinalPositioningConfig(
            execution_mode=exec_mode,
            speed_mm_s=speed_val,
            pos_tol_mm=2.0,
            use_imu_heading=False,
        )
        cfg.validate()
        calib_snapshot = dict(self._calib_data)
        self._apply_chassis_linear_calibration()
        if isinstance(self.chassis_backend, ChassisBridge):
            self.chassis_backend.odometry_scale = 1.0

        view_mode = "depth" if self.viewModeCombo.currentIndex() == 1 else "color"
        show_overlay = self.overlayCheck.isChecked()
        show_idx = bool(self.showCornerIdxCheck.isChecked())
        self.targetMoveProgressBar.setValue(0)
        self.targetMoveStatusLbl.setText(
            f"步骤4 下发位移指令 ({exec_mode})：目标 dx={dx_val:+.1f} mm，速度 {speed_val:.1f} mm/s (仅 X 向)..."
        )

        def _job(worker: _TaskWorker) -> dict[str, Any]:
            wf = LongitudinalTargetPositioningWorkflow(
                calib_data=calib_snapshot,
                chassis=self.guarded_chassis,
                camera=self.cam_ad,
                guard=self.guard,
                cfg=cfg,
                step_hook=self._step_hook,
            )

            def _on_progress(p: dict[str, Any]) -> None:
                worker.progress_ready.emit({"task_kind": "target_x", **p})

            last_emit_t = [0.0]

            def _on_frame(rgbd: AlignedRGBD, _uv: Any, est: dict[str, Any]) -> None:
                now = time.monotonic()
                if (now - last_emit_t[0]) < 0.18:
                    return
                last_emit_t[0] = now
                pre_grid = est.get("_grid") if isinstance(est, dict) else None
                rgb, info_str, diag, hud_lines, frozen = prepare_rgbd_overlay_payload(
                    rgbd,
                    view_mode=view_mode,
                    show_overlay=show_overlay,
                    calib_data=calib_snapshot,
                    vision_frozen=bool(self.guard.vision_frozen) if self.guard is not None else False,
                    pre_grid=pre_grid,
                    pre_uv=_uv if pre_grid is None else None,
                    selected_target=sel,
                    show_corner_indices=show_idx,
                )
                grid_arr = diag.pop("grid", None)
                self._cache_preview_state(rgbd, grid_arr)
                worker.frame_ready.emit(rgb, info_str, diag, hud_lines, frozen)

            use_cam = self._cam_connected and (self.cam_ad is not None)
            return wf.run(
                target_dx_mm=dx_val if exec_mode == "distance_only" else None,
                target_corner_rc=corner_rc,
                on_progress=_on_progress,
                on_frame=_on_frame if use_cam else None,
                abort_check=lambda: self._abort_event.is_set(),
            )

        self._run_in_worker(
            "target_move_x",
            _job,
            owns_camera=(exec_mode == "visual_x_closed_loop" or (self._cam_connected and self.cam_ad is not None)),
        )

    def on_confirm_hover_retract_clicked(self) -> None:
        self._set_hover_waiting_ui(False)
        self._hover_event.set()
        self.append_log("INFO", "已确认塞尺测量，正在控制 Z 轴以 35 mm/s（驱动安全上限）回顶 0.0 mm...")

    # ------------------------------------------------------------------
    # Tab 3 Manual Chassis & Audit Table
    # ------------------------------------------------------------------

    def _on_manual_chassis(self, vx_dir: float, wz_dir: float) -> None:
        if (not self._hw_connected) or self.guarded_chassis is None:
            return
        vx = float(self.manVxSpin.value()) * vx_dir
        wz = float(self.manWzSpin.value()) * wz_dir
        try:
            sent_vx, sent_wz = self.guarded_chassis.set_velocity_mm_s(vx, wz, duration_s=0.6)
            self.append_log("CHASSIS", f"手动发速: vx={sent_vx:.1f} mm/s, wz={sent_wz:.3f} rad/s")
        except SafetyInterlockError as exc:
            self.append_log("INTERLOCK", str(exc))
            self.refresh_audit_table()
            if self.interactive_dialogs:
                QMessageBox.warning(self, "双向互锁已拦截底盘运动", str(exc))

    def _update_manual_dist_preview(self, *_args: Any) -> None:
        dist = float(self.manDistSpin.value())
        fwd_s = float(self.manFwdSpeedSpin.value())
        bwd_s = float(self.manBwdSpeedSpin.value())
        t_fwd = dist / max(fwd_s, 0.1)
        t_bwd = dist / max(bwd_s, 0.1)
        self.manDistStatusLbl.setText(
            f"定距就绪：总位移 {dist:.1f} mm · 预计 前进 {t_fwd:.1f} s ({fwd_s:.1f} mm/s) / 后退 {t_bwd:.1f} s ({bwd_s:.1f} mm/s)"
        )

    def _on_speed_preset_clicked(self, spd: float) -> None:
        self.manVxSpin.setValue(float(spd))

    def _on_man_vx_changed(self, val: float) -> None:
        for sp in (self.manFwdSpeedSpin, self.manBwdSpeedSpin):
            sp.blockSignals(True)
            sp.setValue(float(val))
            sp.blockSignals(False)
        self._update_manual_dist_preview()

    def _execute_chassis_distance_move(self, dist_mm: float, spd_mm_s: float) -> None:
        if (not self._hw_connected) or self.guarded_chassis is None:
            return
        self._apply_chassis_linear_calibration()
        if isinstance(self.chassis_backend, ChassisBridge):
            self.chassis_backend.odometry_scale = 1.0
        self.manDistProgressBar.setValue(0)
        self.manDistStatusLbl.setText(
            f"定距启动：目标 {dist_mm:+.1f} mm，速度 {spd_mm_s:.1f} mm/s (纯直线 wz=0)..."
        )

        def _job(worker: _TaskWorker) -> dict[str, Any]:
            return self.guarded_chassis.move_linear_distance_mm(
                float(dist_mm),
                speed_mm_s=float(spd_mm_s),
                pos_tol_mm=1.5,
                settle_s=0.25,
                use_imu_heading=False,
                abort_check=lambda: self._abort_event.is_set(),
                on_progress=lambda p: worker.progress_ready.emit({"task_kind": "manual_dist", **p}),
            )

        self._run_in_worker("manual_dist_move", _job, owns_camera=False)

    def _on_manual_chassis_distance(self, direction: float) -> None:
        dist_mm = float(self.manDistSpin.value()) * float(direction)
        spd_mm_s = (
            float(self.manFwdSpeedSpin.value())
            if float(direction) > 0.0
            else float(self.manBwdSpeedSpin.value())
        )
        self._execute_chassis_distance_move(dist_mm, spd_mm_s)

    def _on_return_chassis_zero_clicked(self) -> None:
        if (not self._hw_connected) or self.guarded_chassis is None:
            return
        cur_odom = self.guarded_chassis.get_odom_state()
        if not cur_odom.valid:
            self.append_log("WARN", "底盘里程计无效/过期，无法执行回原点。")
            return
        delta_mm = -float(cur_odom.x_mm)
        if abs(delta_mm) <= 1.5:
            self.manDistProgressBar.setValue(100)
            self.manDistStatusLbl.setText(f"当前已在原点附近：X={cur_odom.x_mm:+.1f} mm。")
            self.append_log("CHASSIS", f"当前里程 X={cur_odom.x_mm:+.1f} mm 已在原点 ±1.5 mm 内。")
            return
        if abs(delta_mm) > 5000.0:
            self.append_log("WARN", f"回原点需移动 {delta_mm:+.1f} mm 超出 ±5000 mm 安全范围，已取消。")
            return
        spd_mm_s = (
            float(self.manFwdSpeedSpin.value())
            if delta_mm > 0.0
            else float(self.manBwdSpeedSpin.value())
        )
        self._execute_chassis_distance_move(delta_mm, spd_mm_s)

    def _on_stop_chassis_dist_move(self) -> None:
        if self._task_active:
            self._abort_event.set()
        if self.guarded_chassis is not None:
            try:
                self.guarded_chassis.brake_and_lock(settle_s=0.0)
            except Exception:
                if self.chassis_backend is not None:
                    self.chassis_backend.stop()
        self.manDistStatusLbl.setText("定距操作已手动刹停锁定。")
        self.append_log("CHASSIS", "定距行走已手动刹停锁定。")

    def _on_manual_chassis_stop(self) -> None:
        if (not self._hw_connected) or self.guarded_chassis is None:
            return
        self.guarded_chassis.brake_and_lock(settle_s=0.05)
        self.append_log("CHASSIS", "底盘已刹停锁定。")

    def _on_zero_odom_clicked(self) -> None:
        if (not self._hw_connected) or self.guarded_chassis is None:
            return
        self.guarded_chassis.zero_odom()
        self.append_log("CHASSIS", "累计里程计已清零。")

    def refresh_audit_table(self) -> None:
        if self.guard is None:
            return
        rows = list(self.guard.audit_log[-60:])
        self.auditTable.setRowCount(len(rows))
        for r_idx, entry in enumerate(reversed(rows)):
            vals = (
                f"{entry.get('timestamp_s', 0.0):.2f}",
                str(entry.get("event", "")),
                str(entry.get("detail", entry.get("reason", ""))),
            )
            for c_idx, txt in enumerate(vals):
                self.auditTable.setItem(r_idx, c_idx, QTableWidgetItem(txt))

    # ------------------------------------------------------------------
    # Clean Shutdown
    # ------------------------------------------------------------------

    def closeEvent(self, event) -> None:  # noqa: N802
        self._telemetry_timer.stop()
        self._preview_stop.set()
        if self._preview_thread is not None:
            self._preview_thread.wait(2000)
            self._preview_thread = None
        if self._worker is not None and self._worker.isRunning():
            self.trigger_estop()
            self._worker.wait(2500)
        self._cleanup_backends()
        super().closeEvent(event)


def _build_arg_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description="RoverStudio Hand-Eye Calibration & Visual Penetration GUI")
    p.add_argument("--mock", action="store_true", help="Start with offline simulation checked")
    p.add_argument("--calib", type=Path, default=None, help="Optional calib_mount_a.yaml to preload")
    p.add_argument("--theme", choices=("dark", "light"), default="dark")
    return p


def main(argv: list[str] | None = None) -> int:
    args = _build_arg_parser().parse_args(argv)
    app = QApplication.instance() or QApplication(sys.argv)
    ensure_offscreen_chinese_fonts(app)
    win = HandEyeCalibrationWindow(
        mock_default=bool(args.mock),
        initial_calib_path=args.calib,
        theme=args.theme,
    )
    win.show()
    return app.exec()


if __name__ == "__main__":
    raise SystemExit(main())

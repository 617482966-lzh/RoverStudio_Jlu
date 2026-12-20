# -*- coding: utf-8 -*-
"""D455F v2 单路 16:9 同帧石块分割与三维测量画面、地面基准框选及尺寸表组件。"""

from __future__ import annotations

from collections import deque
from pathlib import Path
import time

import numpy as np
from PySide6.QtCore import QPointF, QRectF, Qt, Signal
from PySide6.QtGui import QColor, QFont, QImage, QPainter, QPen
from PySide6.QtWidgets import (
    QAbstractItemView,
    QCheckBox,
    QComboBox,
    QDoubleSpinBox,
    QFileDialog,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QHeaderView,
    QLabel,
    QLineEdit,
    QPushButton,
    QSizePolicy,
    QSplitter,
    QTableWidget,
    QTableWidgetItem,
    QVBoxLayout,
    QWidget,
)

from vision_bridge import (
    STATUS_TEXT,
    default_calib_yaml_path,
    default_model_path,
    default_output_dir,
    format_extrinsics_badge,
    load_d455f_extrinsics,
)

VIEW_MODE_DUAL = "dual"
VIEW_MODE_SEG_ONLY = "seg"
VIEW_MODE_RGB_ONLY = "rgb"

VIEW_MODE_CYCLE = (VIEW_MODE_DUAL, VIEW_MODE_SEG_ONLY, VIEW_MODE_RGB_ONLY)
VIEW_MODE_LABELS = {
    VIEW_MODE_DUAL: "左右双画面",
    VIEW_MODE_SEG_ONLY: "仅分割大图",
    VIEW_MODE_RGB_ONLY: "仅RGB大图",
}


class VisionAspectPreview(QWidget):
    """严格维持 16:9 显示比例的视觉画布（支持框选地面基准 ROI 与左键点击目标解算）。"""

    selected = Signal(object)
    point_clicked = Signal(float, float)
    point_cleared = Signal()

    def __init__(
        self,
        title: str,
        empty_text: str,
        *,
        allow_roi: bool = False,
        allow_point_pick: bool = True,
        parent=None,
    ) -> None:
        super().__init__(parent)
        self.title = title
        self.empty_text = empty_text
        self.allow_roi = bool(allow_roi)
        self.allow_point_pick = bool(allow_point_pick)
        self.selecting = False
        self.anchor: tuple[int, int] | None = None
        self.roi: tuple[int, int, int, int] | None = None
        self.board_grid: np.ndarray | None = None
        self.board_ref_rc: tuple[int, int] = (0, 7)
        self.target_uv: tuple[float, float] | None = None
        self.target_label: str = ""

        self.image: QImage | None = None
        self.array: np.ndarray | None = None
        self.sequence = 0
        self.painted_sequence = 0
        self.displayed_times: deque[float] = deque(maxlen=1800)
        self._dark_theme = True

        self.setMinimumSize(180, 102)
        self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding)

    def set_theme(self, dark: bool) -> None:
        self._dark_theme = bool(dark)
        self.update()

    def viewport_rect(self) -> QRectF:
        """计算当前控件内居中最大严格 16:9 视口区域。"""
        avail_w = max(16.0, float(self.width()) - 4.0)
        avail_h = max(9.0, float(self.height()) - 4.0)
        if avail_w / avail_h >= 16.0 / 9.0:
            vh = avail_h
            vw = vh * 16.0 / 9.0
        else:
            vw = avail_w
            vh = vw * 9.0 / 16.0
        ox = (float(self.width()) - vw) / 2.0
        oy = (float(self.height()) - vh) / 2.0
        return QRectF(ox, oy, vw, vh)

    def set_frame(self, value) -> None:
        sequence, array, _arrival = value
        if sequence == self.sequence and self.image is not None:
            return
        self.sequence = int(sequence)
        contig = np.ascontiguousarray(array)
        self.array = contig
        h, w = contig.shape[:2]
        self.image = QImage(
            contig.data, w, h, contig.strides[0], QImage.Format.Format_BGR888
        )
        self.update()

    def clear(self) -> None:
        self.image = None
        self.array = None
        self.sequence = 0
        self.painted_sequence = 0
        self.board_grid = None
        self.target_uv = None
        self.target_label = ""
        self.update()

    def set_board_grid(
        self,
        grid: np.ndarray | None,
        ref_rc: tuple[int, int] = (0, 7),
    ) -> None:
        """Set detected 11x8 chessboard corner grid overlay in image pixels."""
        self.board_grid = np.asarray(grid, dtype=np.float32) if grid is not None else None
        self.board_ref_rc = (int(ref_rc[0]), int(ref_rc[1]))
        self.update()

    def set_target_marker(
        self,
        uv: tuple[float, float] | None,
        label: str = "",
    ) -> None:
        """Set active target crosshair position in image pixels."""
        self.target_uv = (float(uv[0]), float(uv[1])) if uv is not None else None
        self.target_label = str(label or "")
        self.update()

    def clear_overlays(self) -> None:
        self.board_grid = None
        self.target_uv = None
        self.target_label = ""
        self.update()

    def _source_size(self) -> tuple[int, int]:
        if self.image is not None:
            return int(self.image.width()), int(self.image.height())
        return 1280, 720

    def _image_point_float(self, position) -> tuple[float, float]:
        rect = self.viewport_rect()
        src_w, src_h = self._source_size()
        rx = (float(position.x()) - rect.x()) / max(1.0, rect.width())
        ry = (float(position.y()) - rect.y()) / max(1.0, rect.height())
        px = max(0.0, min(1.0, rx)) * src_w
        py = max(0.0, min(1.0, ry)) * src_h
        return px, py

    def _image_point(self, position) -> tuple[int, int]:
        px, py = self._image_point_float(position)
        return int(round(px)), int(round(py))

    def mousePressEvent(self, event) -> None:
        if (
            self.allow_roi
            and self.selecting
            and event.button() == Qt.MouseButton.LeftButton
        ):
            self.anchor = self._image_point(event.position())
            return
        if self.allow_point_pick and self.image is not None:
            vp = self.viewport_rect()
            if vp.contains(event.position()):
                if event.button() == Qt.MouseButton.LeftButton:
                    u, v = self._image_point_float(event.position())
                    self.point_clicked.emit(u, v)
                    return
                if event.button() == Qt.MouseButton.RightButton:
                    self.point_cleared.emit()
                    return
        super().mousePressEvent(event)

    def mouseMoveEvent(self, event) -> None:
        if self.allow_roi and self.selecting and self.anchor is not None:
            end = self._image_point(event.position())
            self.roi = (*self.anchor, *end)
            self.update()
            return
        super().mouseMoveEvent(event)

    def mouseReleaseEvent(self, event) -> None:
        if self.allow_roi and self.selecting and self.anchor is not None:
            end = self._image_point(event.position())
            x0, x1 = sorted((self.anchor[0], end[0]))
            y0, y1 = sorted((self.anchor[1], end[1]))
            self.anchor = None
            if (x1 - x0) >= 8 and (y1 - y0) >= 8:
                self.roi = (x0, y0, x1, y1)
                self.selecting = False
                self.unsetCursor()
                self.selected.emit(self.roi)
            else:
                self.roi = None
            self.update()
            return
        super().mouseReleaseEvent(event)

    def paintEvent(self, _event) -> None:
        painter = QPainter(self)
        painter.setRenderHint(QPainter.RenderHint.Antialiasing, True)
        bg = QColor("#12122a") if self._dark_theme else QColor("#dfe6ee")
        vp_bg = QColor("#0d101b") if self._dark_theme else QColor("#1e2633")
        border = QColor("#383b58") if self._dark_theme else QColor("#9cb0c4")
        painter.fillRect(self.rect(), bg)

        vp = self.viewport_rect()
        painter.fillRect(vp, vp_bg)
        if self.image is not None:
            painter.drawImage(vp, self.image)
            if self.painted_sequence != self.sequence:
                self.displayed_times.append(time.perf_counter())
                self.painted_sequence = self.sequence
        else:
            painter.setPen(QColor("#94a3b8"))
            painter.setFont(QFont("Microsoft YaHei UI", 10))
            painter.drawText(vp, Qt.AlignmentFlag.AlignCenter, self.empty_text)

        if self.roi is not None:
            src_w, src_h = self._source_size()
            x0, y0, x1, y1 = self.roi
            sx = vp.width() / max(1, src_w)
            sy = vp.height() / max(1, src_h)
            roi_rect = QRectF(
                vp.x() + x0 * sx,
                vp.y() + y0 * sy,
                (x1 - x0) * sx,
                (y1 - y0) * sy,
            )
            painter.setPen(QPen(QColor("#fbbf24"), 2, Qt.PenStyle.DashLine))
            painter.setBrush(QColor(251, 191, 36, 32))
            painter.drawRect(roi_rect)

        src_w, src_h = self._source_size()
        sx = vp.width() / max(1, src_w)
        sy = vp.height() / max(1, src_h)

        if self.board_grid is not None and self.board_grid.ndim == 3 and self.board_grid.shape[2] == 2:
            rows, cols = self.board_grid.shape[:2]
            if rows >= 2 and cols >= 2:
                def _to_vp(u_px: float, v_px: float) -> QPointF:
                    return QPointF(vp.x() + u_px * sx, vp.y() + v_px * sy)

                corners = [
                    _to_vp(float(self.board_grid[0, 0, 0]), float(self.board_grid[0, 0, 1])),
                    _to_vp(float(self.board_grid[0, -1, 0]), float(self.board_grid[0, -1, 1])),
                    _to_vp(float(self.board_grid[-1, -1, 0]), float(self.board_grid[-1, -1, 1])),
                    _to_vp(float(self.board_grid[-1, 0, 0]), float(self.board_grid[-1, 0, 1])),
                ]
                painter.setPen(QPen(QColor("#22d3ee"), 1.8))
                for idx in range(4):
                    painter.drawLine(corners[idx], corners[(idx + 1) % 4])

                painter.setPen(Qt.PenStyle.NoPen)
                painter.setBrush(QColor(74, 222, 128, 220))
                for r_i in range(rows):
                    for c_i in range(cols):
                        pt = _to_vp(
                            float(self.board_grid[r_i, c_i, 0]),
                            float(self.board_grid[r_i, c_i, 1]),
                        )
                        painter.drawEllipse(pt, 2.2, 2.2)

                rr, rc = self.board_ref_rc
                if 0 <= rr < rows and 0 <= rc < cols:
                    ref_pt = _to_vp(
                        float(self.board_grid[rr, rc, 0]),
                        float(self.board_grid[rr, rc, 1]),
                    )
                    painter.setPen(QPen(QColor("#fbbf24"), 2.0))
                    painter.setBrush(Qt.BrushStyle.NoBrush)
                    painter.drawEllipse(ref_pt, 6.0, 6.0)

        if self.target_uv is not None:
            tx = vp.x() + self.target_uv[0] * sx
            ty = vp.y() + self.target_uv[1] * sy
            if vp.contains(QPointF(tx, ty)):
                painter.setPen(QPen(QColor("#ff6b35"), 2.0))
                painter.setBrush(Qt.BrushStyle.NoBrush)
                painter.drawEllipse(QPointF(tx, ty), 8.5, 8.5)
                painter.drawLine(QPointF(tx - 13.0, ty), QPointF(tx + 13.0, ty))
                painter.drawLine(QPointF(tx, ty - 13.0), QPointF(tx, ty + 13.0))
                if self.target_label:
                    painter.setFont(QFont("Microsoft YaHei UI", 8))
                    tw = painter.fontMetrics().horizontalAdvance(self.target_label) + 10
                    lx = min(max(vp.x() + 4.0, tx + 11.0), vp.right() - tw - 4.0)
                    ly = max(vp.y() + 4.0, ty - 22.0)
                    lbl_rect = QRectF(lx, ly, tw, 18.0)
                    painter.fillRect(lbl_rect, QColor(12, 16, 28, 210))
                    painter.setPen(QColor("#ffedd5"))
                    painter.drawText(lbl_rect, Qt.AlignmentFlag.AlignCenter, self.target_label)

        painter.setPen(QPen(border, 1.2))
        painter.setBrush(Qt.BrushStyle.NoBrush)
        painter.drawRect(vp)

        # 左上角紧凑画幅角标
        badge = f"{self.title} · 16:9"
        painter.setFont(QFont("Microsoft YaHei UI", 9))
        bw = painter.fontMetrics().horizontalAdvance(badge) + 14
        badge_rect = QRectF(vp.x() + 6, vp.y() + 6, bw, 20)
        painter.fillRect(badge_rect, QColor(12, 16, 28, 190))
        painter.setPen(QColor("#e2e8f0"))
        painter.drawText(badge_rect, Qt.AlignmentFlag.AlignCenter, badge)


class VisionMeasurementPanel(QWidget):
    """融合主控中栏：D455F 单路 16:9 同帧石块分割与三维尺寸大图 + 自动外参/视觉定位 + 9列石块测量表。"""

    start_stop_requested = Signal()
    select_roi_requested = Signal()
    auto_roi_requested = Signal()
    roi_selected = Signal(object)
    save_current_requested = Signal()
    config_changed = Signal()

    extrinsics_loaded = Signal(dict)
    extrinsics_error = Signal(str)
    detect_board_requested = Signal()
    target_point_clicked = Signal(float, float)
    target_cleared = Signal()
    rock_row_selected = Signal(int)
    apply_target_displacement_requested = Signal(float)
    move_to_target_requested = Signal(float)

    def __init__(self, parent=None) -> None:
        super().__init__(parent)
        self.setObjectName("visionPanel")
        self._dark_theme = True
        self._running = False
        self._view_mode = VIEW_MODE_SEG_ONLY
        self._calib_data: dict | None = None
        self._calib_path: str = default_calib_yaml_path()
        self._active_target_dx_mm: float | None = None
        self._chassis_ready = False
        self._build_ui()

    def _build_ui(self) -> None:
        outer_layout = QVBoxLayout(self)
        outer_layout.setContentsMargins(0, 0, 0, 0)
        outer_layout.setSpacing(0)

        self.vision_group = QGroupBox(
            "D455F v2 · 同帧石块分割与三维尺寸测量 (16:9 大视图)"
        )
        self.vision_group.setObjectName("visionGroup")
        layout = QVBoxLayout(self.vision_group)
        layout.setContentsMargins(6, 7, 6, 5)
        layout.setSpacing(4)

        # 1. 高频工具栏（单行紧凑排列，最大化下方 16:9 画面可视高度）
        toolbar = QHBoxLayout()
        toolbar.setSpacing(3)

        self.start_btn = QPushButton("开始识别")
        self.start_btn.setObjectName("visionStartBtn")
        self.start_btn.setSizePolicy(
            QSizePolicy.Policy.Minimum, QSizePolicy.Policy.Fixed
        )
        self.start_btn.clicked.connect(self.start_stop_requested.emit)
        toolbar.addWidget(self.start_btn)

        self.near_check = QCheckBox("近距")
        self.near_check.setObjectName("visionNearCheck")
        self.near_check.setSizePolicy(
            QSizePolicy.Policy.Minimum, QSizePolicy.Policy.Fixed
        )
        self.near_check.setToolTip(
            "近距测量模式：临时调整 SDK 视差范围测量近处目标，停止或关闭时恢复原深度表"
        )
        self.near_check.toggled.connect(lambda _v: self.config_changed.emit())
        toolbar.addWidget(self.near_check)

        self.sparse_check = QCheckBox("稀疏≈")
        self.sparse_check.setObjectName("visionSparseCheck")
        self.sparse_check.setSizePolicy(
            QSizePolicy.Policy.Minimum, QSizePolicy.Policy.Fixed
        )
        self.sparse_check.setChecked(True)
        self.sparse_check.setToolTip("启用稀疏深度估计，估算轴标注 ≈")
        self.sparse_check.toggled.connect(lambda _v: self.config_changed.emit())
        toolbar.addWidget(self.sparse_check)

        self.select_roi_btn = QPushButton("框选基准")
        self.select_roi_btn.setObjectName("visionSelectRoiBtn")
        self.select_roi_btn.setSizePolicy(
            QSizePolicy.Policy.Minimum, QSizePolicy.Policy.Fixed
        )
        self.select_roi_btn.setEnabled(False)
        self.select_roi_btn.clicked.connect(self._on_select_roi_clicked)
        toolbar.addWidget(self.select_roi_btn)

        self.auto_roi_btn = QPushButton("自动基准")
        self.auto_roi_btn.setObjectName("visionAutoRoiBtn")
        self.auto_roi_btn.setSizePolicy(
            QSizePolicy.Policy.Minimum, QSizePolicy.Policy.Fixed
        )
        self.auto_roi_btn.setEnabled(False)
        self.auto_roi_btn.clicked.connect(self._on_auto_roi_clicked)
        toolbar.addWidget(self.auto_roi_btn)

        self.view_mode_btn = QPushButton("仅分割大图")
        self.view_mode_btn.setObjectName("visionViewModeBtn")
        self.view_mode_btn.clicked.connect(self.cycle_view_mode)
        self.view_mode_btn.setVisible(False)
        toolbar.addWidget(self.view_mode_btn)

        self.params_toggle_btn = QPushButton("参数 ▼")
        self.params_toggle_btn.setObjectName("visionParamsToggleBtn")
        self.params_toggle_btn.setSizePolicy(
            QSizePolicy.Policy.Minimum, QSizePolicy.Policy.Fixed
        )
        self.params_toggle_btn.setCheckable(True)
        self.params_toggle_btn.toggled.connect(self._on_params_toggled)
        toolbar.addWidget(self.params_toggle_btn)

        self.save_btn = QPushButton("保存当前组 (F8)")
        self.save_btn.setObjectName("visionSaveBtn")
        self.save_btn.setSizePolicy(
            QSizePolicy.Policy.Minimum, QSizePolicy.Policy.Fixed
        )
        self.save_btn.setEnabled(False)
        self.save_btn.clicked.connect(self.save_current_requested.emit)
        toolbar.addWidget(self.save_btn)

        self.telemetry_label = QLabel("未启动 · 1280×720@30")
        self.telemetry_label.setObjectName("visionTelemetryLabel")
        self.telemetry_label.setSizePolicy(
            QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Preferred
        )
        self.reference_label = QLabel("自动基准")
        self.reference_label.setObjectName("visionReferenceLabel")
        self.reference_label.setSizePolicy(
            QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Preferred
        )
        self.reference_label.setAlignment(
            Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter
        )
        toolbar.addWidget(self.telemetry_label, 4)
        toolbar.addWidget(self.reference_label, 5)
        layout.addLayout(toolbar)

        # 1.5 手眼外参状态与目标三维坐标/纵向位移解算栏（单行紧凑排列）
        extrinsics_bar = QHBoxLayout()
        extrinsics_bar.setContentsMargins(0, 0, 0, 0)
        extrinsics_bar.setSpacing(4)

        self.extrinsics_label = QLabel("外参:未加载")
        self.extrinsics_label.setObjectName("visionExtrinsicsLabel")
        self.extrinsics_label.setSizePolicy(
            QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Preferred
        )
        extrinsics_bar.addWidget(self.extrinsics_label, 3)

        self.target_readout_label = QLabel("左键点选画面/石块或点「标定板」解算 ΔX")
        self.target_readout_label.setObjectName("visionTargetReadoutLabel")
        self.target_readout_label.setSizePolicy(
            QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Preferred
        )
        extrinsics_bar.addWidget(self.target_readout_label, 5)

        self.detect_board_btn = QPushButton("标定板")
        self.detect_board_btn.setObjectName("visionDetectBoardBtn")
        self.detect_board_btn.setMinimumWidth(52)
        self.detect_board_btn.setSizePolicy(
            QSizePolicy.Policy.Minimum, QSizePolicy.Policy.Fixed
        )
        self.detect_board_btn.setEnabled(False)
        self.detect_board_btn.setToolTip("在当前 D455F 画面中识别 GP290 11×8 标定板并定位基准角点")
        self.detect_board_btn.clicked.connect(self.detect_board_requested.emit)
        extrinsics_bar.addWidget(self.detect_board_btn)

        self.apply_target_btn = QPushButton("填位移")
        self.apply_target_btn.setObjectName("visionApplyTargetBtn")
        self.apply_target_btn.setMinimumWidth(52)
        self.apply_target_btn.setSizePolicy(
            QSizePolicy.Policy.Minimum, QSizePolicy.Policy.Fixed
        )
        self.apply_target_btn.setEnabled(False)
        self.apply_target_btn.setToolTip("将解算出的底盘纵向位移 |ΔX| 填入左侧底盘定距框")
        self.apply_target_btn.clicked.connect(self._on_apply_target_clicked)
        extrinsics_bar.addWidget(self.apply_target_btn)

        self.move_target_btn = QPushButton("定距对位")
        self.move_target_btn.setObjectName("visionMoveTargetBtn")
        self.move_target_btn.setMinimumWidth(64)
        self.move_target_btn.setSizePolicy(
            QSizePolicy.Policy.Minimum, QSizePolicy.Policy.Fixed
        )
        self.move_target_btn.setEnabled(False)
        self.move_target_btn.setToolTip("直接指令底盘按解算出的 ΔX 进行纯直线定距对位（无旋转）")
        self.move_target_btn.clicked.connect(self._on_move_target_clicked)
        extrinsics_bar.addWidget(self.move_target_btn)
        layout.addLayout(extrinsics_bar)

        # 2. 低频参数抽屉（默认收起，保证主视口空间）
        self.params_drawer = QWidget()
        self.params_drawer.setObjectName("visionParamsDrawer")
        self.params_drawer.setVisible(False)
        drawer_grid = QGridLayout(self.params_drawer)
        drawer_grid.setContentsMargins(4, 2, 4, 4)
        drawer_grid.setHorizontalSpacing(6)
        drawer_grid.setVerticalSpacing(4)

        drawer_grid.addWidget(QLabel("分割模型:"), 0, 0)
        self.model_edit = QLineEdit(default_model_path())
        self.model_edit.setObjectName("visionModelEdit")
        self.model_edit.textChanged.connect(lambda _t: self.config_changed.emit())
        drawer_grid.addWidget(self.model_edit, 0, 1, 1, 3)

        self.model_browse_btn = QPushButton("选择")
        self.model_browse_btn.setObjectName("visionModelBrowseBtn")
        self.model_browse_btn.setFixedWidth(44)
        self.model_browse_btn.clicked.connect(self._browse_model)
        drawer_grid.addWidget(self.model_browse_btn, 0, 4)

        drawer_grid.addWidget(QLabel("置信度:"), 0, 5)
        self.conf_spin = QDoubleSpinBox()
        self.conf_spin.setObjectName("visionConfSpin")
        self.conf_spin.setRange(0.01, 0.99)
        self.conf_spin.setSingleStep(0.05)
        self.conf_spin.setDecimals(2)
        self.conf_spin.setValue(0.50)
        self.conf_spin.setFixedWidth(68)
        self.conf_spin.valueChanged.connect(lambda _v: self.config_changed.emit())
        drawer_grid.addWidget(self.conf_spin, 0, 6)

        drawer_grid.addWidget(QLabel("保存目录:"), 1, 0)
        self.output_edit = QLineEdit(default_output_dir())
        self.output_edit.setObjectName("visionOutputEdit")
        self.output_edit.textChanged.connect(lambda _t: self.config_changed.emit())
        drawer_grid.addWidget(self.output_edit, 1, 1, 1, 3)

        self.output_browse_btn = QPushButton("选择")
        self.output_browse_btn.setObjectName("visionOutputBrowseBtn")
        self.output_browse_btn.setFixedWidth(44)
        self.output_browse_btn.clicked.connect(self._browse_output)
        drawer_grid.addWidget(self.output_browse_btn, 1, 4)

        drawer_grid.addWidget(QLabel("IR投射:"), 1, 5)
        self.emitter_combo = QComboBox()
        self.emitter_combo.setObjectName("visionEmitterCombo")
        for label, value in (
            ("保持当前", "unchanged"),
            ("开启", "on"),
            ("关闭", "off"),
        ):
            self.emitter_combo.addItem(label, value)
        self.emitter_combo.currentIndexChanged.connect(
            lambda _i: self.config_changed.emit()
        )
        drawer_grid.addWidget(self.emitter_combo, 1, 6)

        self.link_context_check = QCheckBox("F8 保存时联动记录当前车姿 / 贯入力学快照")
        self.link_context_check.setObjectName("visionLinkContextCheck")
        self.link_context_check.setChecked(True)
        self.link_context_check.toggled.connect(lambda _v: self.config_changed.emit())

        drawer_grid.addWidget(QLabel("外参YAML:"), 2, 0)
        self.calib_edit = QLineEdit(default_calib_yaml_path())
        self.calib_edit.setObjectName("visionCalibEdit")
        self.calib_edit.textChanged.connect(lambda _t: self.config_changed.emit())
        drawer_grid.addWidget(self.calib_edit, 2, 1, 1, 3)

        self.calib_browse_btn = QPushButton("选择")
        self.calib_browse_btn.setObjectName("visionCalibBrowseBtn")
        self.calib_browse_btn.setFixedWidth(44)
        self.calib_browse_btn.clicked.connect(self._browse_calib_yaml)
        drawer_grid.addWidget(self.calib_browse_btn, 2, 4)

        self.calib_reload_btn = QPushButton("重载外参")
        self.calib_reload_btn.setObjectName("visionCalibReloadBtn")
        self.calib_reload_btn.clicked.connect(lambda: self.load_extrinsics_yaml())
        drawer_grid.addWidget(self.calib_reload_btn, 2, 5, 1, 2)

        drawer_grid.addWidget(self.link_context_check, 3, 0, 1, 7)

        layout.addWidget(self.params_drawer)

        # 3. 垂直布局：上方同帧石块分割 16:9 画面，下方 9 列石块测量结果表
        self.body_splitter = QSplitter(Qt.Orientation.Vertical)
        self.body_splitter.setObjectName("visionBodySplitter")
        self.body_splitter.setChildrenCollapsible(False)
        self.body_splitter.setHandleWidth(4)

        self.feeds_container = QWidget()
        self.feeds_container.setObjectName("visionFeedsContainer")
        feeds_layout = QHBoxLayout(self.feeds_container)
        feeds_layout.setContentsMargins(0, 0, 0, 0)
        feeds_layout.setSpacing(5)

        self.rgb_view = VisionAspectPreview(
            "RGB · 地面基准框选",
            "点击「开始识别」显示 D455F 实时 RGB 画面",
            allow_roi=True,
            allow_point_pick=True,
        )
        self.rgb_view.setObjectName("visionRgbView")
        self.rgb_view.selected.connect(self._on_roi_selected)
        self.rgb_view.point_clicked.connect(self.target_point_clicked.emit)
        self.rgb_view.point_cleared.connect(self._on_target_cleared)
        self.rgb_view.setVisible(False)

        self.result_view = VisionAspectPreview(
            "同帧石块分割与三维尺寸(mm)",
            "点击「开始识别」显示同帧石块分割与长 / 宽 / 高标注",
            allow_roi=True,
            allow_point_pick=True,
        )
        self.result_view.setObjectName("visionResultView")
        self.result_view.setMinimumSize(280, 158)
        self.result_view.selected.connect(self._on_roi_selected)
        self.result_view.point_clicked.connect(self.target_point_clicked.emit)
        self.result_view.point_cleared.connect(self._on_target_cleared)

        feeds_layout.addWidget(self.rgb_view, 1)
        feeds_layout.addWidget(self.result_view, 1)
        layout.addWidget(self.feeds_container, 1)
        self.body_splitter.addWidget(self.vision_group)

        # 下方 9 列石块测量结果表
        self.rock_result_group = QGroupBox("识别结果 · 石块三维尺寸测量表")
        self.rock_result_group.setObjectName("rockResultGroup")
        self.rock_result_group.setMinimumHeight(138)
        rock_layout = QVBoxLayout(self.rock_result_group)
        rock_layout.setContentsMargins(6, 7, 6, 4)
        rock_layout.setSpacing(2)

        self.rock_table = QTableWidget(0, 9)
        self.rock_table.setObjectName("visionRockTable")
        self.rock_table.setHorizontalHeaderLabels(
            [
                "#",
                "类别",
                "置信",
                "长\n(mm)",
                "宽\n(mm)",
                "高\n(mm)",
                "面积\n(cm²)",
                "覆盖",
                "状态",
            ]
        )
        self.rock_table.verticalHeader().hide()
        self.rock_table.verticalHeader().setDefaultSectionSize(24)
        self.rock_table.setEditTriggers(QAbstractItemView.EditTrigger.NoEditTriggers)
        self.rock_table.setSelectionBehavior(QAbstractItemView.SelectionBehavior.SelectRows)
        self.rock_table.setSelectionMode(QAbstractItemView.SelectionMode.SingleSelection)
        self.rock_table.cellClicked.connect(lambda row, _col: self.rock_row_selected.emit(int(row)))
        self.rock_table.setAlternatingRowColors(True)
        rock_header = self.rock_table.horizontalHeader()
        rock_header.setDefaultAlignment(Qt.AlignmentFlag.AlignCenter)
        rock_header.setFixedHeight(34)
        rock_header.setMinimumSectionSize(24)
        for col in range(1, 8):
            rock_header.setSectionResizeMode(col, QHeaderView.ResizeMode.Stretch)
        rock_header.setSectionResizeMode(0, QHeaderView.ResizeMode.ResizeToContents)
        rock_header.setSectionResizeMode(8, QHeaderView.ResizeMode.ResizeToContents)
        self.rock_table.setMinimumWidth(330)
        self.rock_table.setMinimumHeight(96)
        self.rock_table.setSizePolicy(
            QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Expanding
        )
        rock_layout.addWidget(self.rock_table, 1)
        self.body_splitter.addWidget(self.rock_result_group)
        self.body_splitter.setStretchFactor(0, 74)
        self.body_splitter.setStretchFactor(1, 26)
        self.body_splitter.setSizes([520, 178])
        outer_layout.addWidget(self.body_splitter, 1)
        self.set_view_mode(self._view_mode)

    def _on_params_toggled(self, expanded: bool) -> None:
        self.params_drawer.setVisible(bool(expanded))
        self.params_toggle_btn.setText("参数 ▲" if expanded else "参数 ▼")

    def cycle_view_mode(self) -> None:
        idx = (VIEW_MODE_CYCLE.index(self._view_mode) + 1) % len(VIEW_MODE_CYCLE)
        self.set_view_mode(VIEW_MODE_CYCLE[idx])

    def set_view_mode(self, mode: str) -> None:
        if mode not in VIEW_MODE_CYCLE:
            mode = VIEW_MODE_SEG_ONLY
        self._view_mode = mode
        self.view_mode_btn.setText(VIEW_MODE_LABELS[mode])
        self.rgb_view.setVisible(mode in (VIEW_MODE_DUAL, VIEW_MODE_RGB_ONLY))
        self.result_view.setVisible(mode in (VIEW_MODE_DUAL, VIEW_MODE_SEG_ONLY))

    def view_mode(self) -> str:
        return self._view_mode

    def _browse_model(self) -> None:
        path, _ = QFileDialog.getOpenFileName(
            self, "选择石块分割模型", self.model_edit.text(), "PyTorch 模型 (*.pt)"
        )
        if path:
            self.model_edit.setText(path)

    def _browse_output(self) -> None:
        path = QFileDialog.getExistingDirectory(
            self, "选择视觉采集保存目录", self.output_edit.text()
        )
        if path:
            self.output_edit.setText(path)

    def _browse_calib_yaml(self) -> None:
        path, _ = QFileDialog.getOpenFileName(
            self,
            "选择 D455F 手眼标定外参 YAML",
            self.calib_edit.text() or default_calib_yaml_path(),
            "YAML (*.yaml *.yml)",
        )
        if path:
            self.calib_edit.setText(path)
            self.load_extrinsics_yaml(path)

    def _refresh_extrinsics_style(self, loaded: bool) -> None:
        if loaded:
            color = "color:#4ade80;" if self._dark_theme else "color:#15803d;"
        else:
            color = "color:#fbbf24;" if self._dark_theme else "color:#9a5700;"
        self.extrinsics_label.setStyleSheet(color)

    def load_extrinsics_yaml(
        self,
        path: str | Path | None = None,
        *,
        emit_signal: bool = True,
    ) -> tuple[bool, str]:
        """Load camera-to-vehicle extrinsics YAML into the D455F panel."""
        target_path = str(path if path is not None else self.calib_edit.text()).strip()
        if not target_path:
            target_path = default_calib_yaml_path()
        if path is not None and self.calib_edit.text().strip() != target_path:
            prev = self.calib_edit.blockSignals(True)
            try:
                self.calib_edit.setText(target_path)
            finally:
                self.calib_edit.blockSignals(prev)
        try:
            data = load_d455f_extrinsics(target_path)
        except Exception as exc:
            self._calib_data = None
            badge, tip = format_extrinsics_badge(None)
            self.extrinsics_label.setText(badge)
            self.extrinsics_label.setToolTip(f"{tip}\n错误：{exc}")
            self._refresh_extrinsics_style(False)
            msg = f"外参加载失败：{exc}"
            if emit_signal:
                self.extrinsics_error.emit(msg)
            return False, msg

        self._calib_data = data
        self._calib_path = str(data.get("_yaml_path") or target_path)
        badge, tip = format_extrinsics_badge(data)
        self.extrinsics_label.setText(badge)
        self.extrinsics_label.setToolTip(tip)
        self._refresh_extrinsics_style(True)
        if emit_signal:
            self.extrinsics_loaded.emit(dict(data))
        return True, badge

    def get_extrinsics_data(self) -> dict | None:
        return dict(self._calib_data) if self._calib_data is not None else None

    def get_extrinsics_path(self) -> str:
        return self.calib_edit.text().strip() or self._calib_path

    def set_board_detection(self, detection: dict | None) -> None:
        ref = (self._calib_data or {}).get("ref_corner") or {"row": 0, "col": 7}
        ref_rc = (int(ref.get("row", 0)), int(ref.get("col", 7)))
        grid = (
            detection.get("grid")
            if (detection is not None and detection.get("detected"))
            else None
        )
        for view in (self.rgb_view, self.result_view):
            view.set_board_grid(grid, ref_rc=ref_rc)

    def _refresh_target_action_buttons(self) -> None:
        has_target = self._active_target_dx_mm is not None
        self.apply_target_btn.setEnabled(has_target)
        self.move_target_btn.setEnabled(bool(has_target and self._chassis_ready))

    def set_chassis_ready_for_target(self, ready: bool) -> None:
        self._chassis_ready = bool(ready)
        self._refresh_target_action_buttons()

    def set_target_result(self, target_sel: dict | None, calc: dict | None) -> None:
        if not target_sel or not calc or not calc.get("valid"):
            self._active_target_dx_mm = None
            for view in (self.rgb_view, self.result_view):
                view.set_target_marker(None, "")
            reason = (
                str(calc.get("reason"))
                if (calc and calc.get("reason"))
                else "左键点选画面/石块或点「标定板」解算 ΔX"
            )
            self.target_readout_label.setText(reason)
            self.target_readout_label.setToolTip(reason)
            self._refresh_target_action_buttons()
            return

        uv = target_sel.get("uv_px")
        lbl = str(target_sel.get("label") or "目标")
        dx_mm = float(calc["chassis_displacement_mm"])
        veh = calc["vehicle_xyz_mm"]
        cam = calc["camera_xyz_mm"]
        dir_lbl = str(calc.get("direction_label") or "")
        short_lbl = f"{lbl} ΔX{dx_mm:+.1f}"
        for view in (self.rgb_view, self.result_view):
            view.set_target_marker(uv, short_lbl)

        self._active_target_dx_mm = dx_mm
        summary = f"目标 {lbl} | ΔX={dx_mm:+.1f}mm {dir_lbl} | V=({veh[0]:+.1f},{veh[1]:+.1f},{veh[2]:+.1f})mm"
        self.target_readout_label.setText(summary)
        self.target_readout_label.setToolTip(
            f"目标：{lbl} @ px=({uv[0]:.1f}, {uv[1]:.1f})\n"
            f"相机坐标 {{C}}: ({cam[0]:+.1f}, {cam[1]:+.1f}, {cam[2]:+.1f}) mm\n"
            f"车体坐标 {{V}}: ({veh[0]:+.1f}, {veh[1]:+.1f}, {veh[2]:+.1f}) mm\n"
            f"底盘纵向位移 ΔX: {dx_mm:+.1f} mm ({dir_lbl}) · 横向偏差 Y: {veh[1]:+.1f} mm"
        )
        self._refresh_target_action_buttons()

    def clear_target_overlay(self) -> None:
        self.set_board_detection(None)
        self.set_target_result(None, None)

    def _on_target_cleared(self) -> None:
        self.clear_target_overlay()
        self.target_cleared.emit()

    def _on_apply_target_clicked(self) -> None:
        if self._active_target_dx_mm is not None:
            self.apply_target_displacement_requested.emit(float(self._active_target_dx_mm))

    def _on_move_target_clicked(self) -> None:
        if self._active_target_dx_mm is not None:
            self.move_to_target_requested.emit(float(self._active_target_dx_mm))

    def _on_select_roi_clicked(self) -> None:
        if self._view_mode == VIEW_MODE_SEG_ONLY:
            self.result_view.selecting = True
            self.result_view.setCursor(Qt.CursorShape.CrossCursor)
        else:
            self.rgb_view.selecting = True
            self.rgb_view.setCursor(Qt.CursorShape.CrossCursor)
        self.select_roi_requested.emit()

    def _on_roi_selected(self, roi) -> None:
        self.roi_selected.emit(roi)

    def _on_auto_roi_clicked(self) -> None:
        for view in (self.rgb_view, self.result_view):
            view.roi = None
            view.selecting = False
            view.unsetCursor()
            view.update()
        self.auto_roi_requested.emit()

    def get_config(self) -> dict:
        return {
            "model": self.model_edit.text().strip() or default_model_path(),
            "conf": float(self.conf_spin.value()),
            "emitter": str(self.emitter_combo.currentData() or "unchanged"),
            "sparse_enhancement": bool(self.sparse_check.isChecked()),
            "near_range": bool(self.near_check.isChecked()),
            "output": self.output_edit.text().strip() or default_output_dir(),
            "link_context": bool(self.link_context_check.isChecked()),
            "calib_yaml": self.calib_edit.text().strip() or default_calib_yaml_path(),
        }

    def apply_config(self, cfg: dict) -> None:
        if cfg.get("model"):
            self.model_edit.setText(str(cfg["model"]))
        if "conf" in cfg:
            try:
                self.conf_spin.setValue(float(cfg["conf"]))
            except (TypeError, ValueError):
                pass
        if cfg.get("emitter") is not None:
            idx = self.emitter_combo.findData(str(cfg["emitter"]))
            if idx >= 0:
                self.emitter_combo.setCurrentIndex(idx)
        if "sparse_enhancement" in cfg:
            self.sparse_check.setChecked(bool(cfg["sparse_enhancement"]))
        if "near_range" in cfg:
            self.near_check.setChecked(bool(cfg["near_range"]))
        if cfg.get("output"):
            self.output_edit.setText(str(cfg["output"]))
        if "link_context" in cfg:
            self.link_context_check.setChecked(bool(cfg["link_context"]))
        if cfg.get("calib_yaml"):
            prev = self.calib_edit.blockSignals(True)
            try:
                self.calib_edit.setText(str(cfg["calib_yaml"]))
            finally:
                self.calib_edit.blockSignals(prev)

    def set_running(self, running: bool, *, fresh: bool = False) -> None:
        self._running = bool(running)
        for widget in (
            self.model_edit,
            self.model_browse_btn,
            self.conf_spin,
            self.emitter_combo,
            self.sparse_check,
            self.near_check,
        ):
            widget.setEnabled(not self._running)
        self.start_btn.setText("停止识别" if self._running else "开始识别")
        self.start_btn.setProperty("running", self._running)
        self.start_btn.style().unpolish(self.start_btn)
        self.start_btn.style().polish(self.start_btn)
        self.auto_roi_btn.setEnabled(self._running)
        self.set_fresh(fresh)
        if not self._running:
            self.rgb_view.clear()
            self.rgb_view.roi = None
            self.result_view.clear()
            self.result_view.roi = None
            self.rock_table.setRowCount(0)
            self.set_target_result(None, None)

    def set_fresh(self, fresh: bool) -> None:
        allow = bool(self._running and fresh)
        self.save_btn.setEnabled(allow)
        self.select_roi_btn.setEnabled(allow)
        self.detect_board_btn.setEnabled(allow)
        self.rock_table.setEnabled(allow)

    def update_result_frame(self, frame) -> None:
        self.result_view.set_frame((frame.sequence, frame.overlay, frame.arrival))
        instances = getattr(frame, "instances", []) or []
        self.rock_table.setRowCount(len(instances))
        est_color = QColor("#fbbf24") if self._dark_theme else QColor("#9a5700")
        ok_color = QColor("#4ade80") if self._dark_theme else QColor("#15803d")

        for r, item in enumerate(instances):
            values = [
                str(item["display_id"]),
                str(item["class_name"]),
                f"{float(item['confidence']):.2f}",
            ]
            for key in ("length_mm", "width_mm", "height_mm", "surface_area_cm2"):
                axis_est = (
                    item.get("axis_status", {}).get(key.removesuffix("_mm"))
                    == "estimated"
                )
                val = item.get(key)
                values.append(("≈" if axis_est else "") + f"{val:.1f}" if val is not None else "—")
            values.append(f"{float(item['depth_coverage_percent']):.0f}%")
            status_code = str(item["dimension_status"])
            values.append(STATUS_TEXT.get(status_code, status_code))

            for c, val in enumerate(values):
                cell = QTableWidgetItem(val)
                cell.setTextAlignment(Qt.AlignmentFlag.AlignCenter)
                if status_code in ("estimated", "partial") and c in (3, 4, 5, 8):
                    cell.setForeground(est_color)
                elif status_code == "ok" and c == 8:
                    cell.setForeground(ok_color)
                if item.get("sparse_support") or item.get("dimension_reasons"):
                    cell.setToolTip(
                        str(
                            dict(
                                quality=item.get("sparse_support"),
                                reasons=item.get("dimension_reasons"),
                            )
                        )
                    )
                self.rock_table.setItem(r, c, cell)
        self.set_fresh(True)

    def set_telemetry_text(self, text: str) -> None:
        self.telemetry_label.setText(str(text))

    def set_reference_text(self, text: str, warning: bool = False) -> None:
        self.reference_label.setText(str(text))
        if warning:
            self.reference_label.setStyleSheet(
                "color:#fbbf24;" if self._dark_theme else "color:#9a5700;"
            )
        else:
            self.reference_label.setStyleSheet("")

    def set_theme(self, dark: bool) -> None:
        self._dark_theme = bool(dark)
        self.rgb_view.set_theme(self._dark_theme)
        self.result_view.set_theme(self._dark_theme)
        self._refresh_extrinsics_style(self._calib_data is not None)

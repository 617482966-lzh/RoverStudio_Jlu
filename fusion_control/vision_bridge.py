# -*- coding: utf-8 -*-
"""D455F v2 视觉石块识别与尺寸测量惰性桥接控制器。

仅在点击“开始识别”且未注入测试替身时导入外部 ``d455f_v1`` 包，
确保底盘、贯入剪切与采集卡在无相机或无 GPU 环境下也能正常启动与测试。
"""

from __future__ import annotations

import itertools
import json
import os
import queue
import sys
import threading
import time
from datetime import datetime
from pathlib import Path
from typing import Any, Callable

import numpy as np
from PySide6.QtCore import QObject, QStandardPaths, QTimer, Signal

PROJECT_ROOT = Path(__file__).resolve().parent.parent

DEFAULT_D455F_ROOT = Path(
    os.environ.get(
        "D455F_PROJECT_ROOT",
        r"C:\Users\www61\OneDrive\JLU\pycharm_code\d455f_v1",
    )
)

STATUS_TEXT: dict[str, str] = {
    "ok": "有效估计",
    "insufficient_depth": "有效深度不足",
    "truncated": "目标超出画面",
    "estimated": "稀疏深度估算",
    "partial": "部分尺寸估算",
    "near_depth_limit": "距离过近，顶部可能缺测",
    "reference_required": "需要支撑基准面",
    "unresolved_relief": "高度/轮廓不可分辨",
    "sync_unknown": "时间域不同",
    "pair_too_far": "RGB-D时间差过大",
}


def default_model_path() -> str:
    candidate = DEFAULT_D455F_ROOT / "models" / "20261103.pt"
    return str(candidate) if candidate.is_file() else "models/20261103.pt"


def default_output_dir() -> str:
    if DEFAULT_D455F_ROOT.is_dir():
        return str(DEFAULT_D455F_ROOT / "captures" / "v2" / "measurement")
    desktop = (
        QStandardPaths.writableLocation(QStandardPaths.StandardLocation.DesktopLocation)
        or os.path.expanduser("~")
    )
    return str(Path(desktop) / "d455f_captures")


def _ensure_project_root_on_path() -> None:
    root_str = str(PROJECT_ROOT)
    if root_str not in sys.path:
        sys.path.insert(0, root_str)


def default_calib_yaml_path() -> str:
    """Return default Mount A camera-to-vehicle extrinsics YAML path."""
    return str(PROJECT_ROOT / "hand_eye_calibration" / "data" / "calib_mount_a.yaml")


def load_d455f_extrinsics(path: str | Path) -> dict[str, Any]:
    """Load and validate ``calib_mount_a.yaml`` (SE(3) ``T_C2V`` and camera height > 0)."""
    _ensure_project_root_on_path()
    from hand_eye_calibration.calibration_workflow import load_calib_yaml

    yaml_path = Path(str(path or "").strip()).expanduser()
    if not yaml_path.is_file():
        raise FileNotFoundError(f"未找到外参标定文件：{yaml_path}")
    data = dict(load_calib_yaml(yaml_path))
    T_C2V = np.asarray(data["T_C2V"], dtype=np.float64)
    if T_C2V.shape != (4, 4) or float(T_C2V[2, 3]) <= 0.0:
        raise ValueError(f"外参 T_C2V 无效（相机高度 t_z={T_C2V[2, 3]:.2f} <= 0）")
    data["_yaml_path"] = str(yaml_path.resolve())
    return data


def format_extrinsics_badge(calib_data: dict[str, Any] | None) -> tuple[str, str]:
    """Format concise extrinsics status text and detailed tooltip."""
    if not calib_data or "T_C2V" not in calib_data:
        return (
            "外参:未加载",
            "未加载标定外参 YAML，可在「参数 ▼」中选择 calib_mount_a.yaml 后重载。",
        )
    euler = calib_data.get("mount_euler_deg") or {}
    pitch_deg = float(euler.get("pitch_down_deg", euler.get("pitch_deg", 0.0)))
    yaw_deg = float(euler.get("yaw_deg", 0.0))
    roll_deg = float(euler.get("roll_deg", 0.0))
    T = np.asarray(calib_data["T_C2V"], dtype=np.float64)
    tx, ty, tz = float(T[0, 3]), float(T[1, 3]), float(T[2, 3])
    s_ground = calib_data.get("s_ground_mm")
    thick = float(calib_data.get("board_thickness_mm") or 0.0)
    rms = calib_data.get("residual_rms_3d_mm")
    badge = f"外参:已载入 · P{pitch_deg:.1f}° Tz{tz:.1f}mm"
    tip_lines = [
        f"YAML: {calib_data.get('_yaml_path', default_calib_yaml_path())}",
        f"姿态 (deg): Pitch={pitch_deg:.2f}°, Yaw={yaw_deg:.2f}°, Roll={roll_deg:.2f}°",
        f"相机中心在车体坐标 {{V}} (mm): X={tx:+.1f}, Y={ty:+.1f}, Z={tz:+.1f}",
        f"s_ground_mm={s_ground if s_ground is not None else '--'} mm · board_thickness={thick:.2f} mm",
        f"标定残差 RMS={float(rms):.2f} mm" if rms is not None else "标定残差 RMS=--",
    ]
    return badge, "\n".join(tip_lines)


def _extract_rgb_intrinsics(frame: Any, width: int, height: int) -> dict[str, Any]:
    """Extract RGB pinhole intrinsics from ``MeasurementFrame.calibration`` or nominal D455F."""
    calib = getattr(frame, "calibration", None)
    if isinstance(calib, dict):
        rgb_prof = (calib.get("profiles") or {}).get("rgb") or {}
        intr = rgb_prof.get("intrinsics") if isinstance(rgb_prof, dict) else None
        if isinstance(intr, dict) and intr.get("fx") and intr.get("fy"):
            prof_w = float(rgb_prof.get("width") or width)
            prof_h = float(rgb_prof.get("height") or height)
            sx = width / prof_w if prof_w > 0 else 1.0
            sy = height / prof_h if prof_h > 0 else 1.0
            raw_c = tuple(float(c) for c in (intr.get("coefficients") or intr.get("coeffs") or ()))
            coeffs = (raw_c + (0.0,) * 5)[:5]
            return {
                "fx": float(intr["fx"]) * sx,
                "fy": float(intr["fy"]) * sy,
                "cx": float(intr.get("ppx", intr.get("cx", width * 0.5))) * sx,
                "cy": float(intr.get("ppy", intr.get("cy", height * 0.5))) * sy,
                "coeffs": coeffs,
            }

    intr_obj = getattr(frame, "intrinsics", None)
    if intr_obj is not None:
        if isinstance(intr_obj, dict) and intr_obj.get("fx") and intr_obj.get("fy"):
            raw_c = tuple(float(c) for c in (intr_obj.get("coeffs") or intr_obj.get("coefficients") or ()))
            return {
                "fx": float(intr_obj["fx"]),
                "fy": float(intr_obj["fy"]),
                "cx": float(intr_obj.get("cx", intr_obj.get("ppx", width * 0.5))),
                "cy": float(intr_obj.get("cy", intr_obj.get("ppy", height * 0.5))),
                "coeffs": (raw_c + (0.0,) * 5)[:5],
            }
        if hasattr(intr_obj, "fx") and hasattr(intr_obj, "fy"):
            raw_c = tuple(float(c) for c in getattr(intr_obj, "coeffs", ()))
            return {
                "fx": float(intr_obj.fx),
                "fy": float(intr_obj.fy),
                "cx": float(getattr(intr_obj, "cx", getattr(intr_obj, "ppx", width * 0.5))),
                "cy": float(getattr(intr_obj, "cy", getattr(intr_obj, "ppy", height * 0.5))),
                "coeffs": (raw_c + (0.0,) * 5)[:5],
            }

    return {
        "fx": 640.0 * (width / 1280.0),
        "fy": 640.0 * (height / 720.0),
        "cx": width * 0.5,
        "cy": height * 0.5,
        "coeffs": (0.0, 0.0, 0.0, 0.0, 0.0),
    }


def build_rgbd_from_vision_frame(frame: Any):
    """Build an ``AlignedRGBD`` wrapper from a D455F ``MeasurementFrame`` (RGB ray-plane safe)."""
    _ensure_project_root_on_path()
    from hand_eye_calibration.adapters import AlignedRGBD

    color = getattr(frame, "rgb", None)
    if color is None:
        color = getattr(frame, "overlay", None)
    if color is None:
        raise ValueError("当前视觉帧缺少 RGB 图像数据。")
    color_bgr = np.ascontiguousarray(color, dtype=np.uint8)
    if color_bgr.ndim != 3 or color_bgr.shape[2] != 3:
        raise ValueError(f"视觉 RGB 图像尺寸无效：{color_bgr.shape}")

    h, w = int(color_bgr.shape[0]), int(color_bgr.shape[1])
    intr = _extract_rgb_intrinsics(frame, w, h)

    # d455f_v1 MeasurementFrame.depth holds native unaligned depth; only accept explicit aligned depth_mm.
    depth_mm = getattr(frame, "depth_mm", None)
    if depth_mm is not None:
        arr_d = np.asarray(depth_mm, dtype=np.float32)
        depth_mm = arr_d if arr_d.shape == (h, w) else None

    return AlignedRGBD(
        color_bgr=color_bgr,
        depth_mm=depth_mm,
        fx=intr["fx"],
        fy=intr["fy"],
        cx=intr["cx"],
        cy=intr["cy"],
        width=w,
        height=h,
        coeffs=intr["coeffs"],
        timestamp_s=float(getattr(frame, "arrival", 0.0) or 0.0),
        frame_number=int(getattr(frame, "sequence", 0) or 0),
    )


def detect_board_on_vision_frame(frame: Any, calib_data: dict[str, Any] | None) -> dict[str, Any]:
    """Detect GP290 11x8 chessboard on a D455F frame and compute camera/vehicle geometry bounds."""
    _ensure_project_root_on_path()
    from hand_eye_calibration.visual_penetration_workflow import detect_calibration_board_in_frame

    rgbd = build_rgbd_from_vision_frame(frame)
    pat = (calib_data or {}).get("pattern_size") or (11, 8)
    cols, rows = int(pat[0]), int(pat[1])
    sq_mm = float((calib_data or {}).get("square_size_mm") or 20.0)
    return detect_calibration_board_in_frame(
        rgbd,
        pattern_cols=cols,
        pattern_rows=rows,
        square_size_mm=sq_mm,
        calib_data=calib_data,
    )


def solve_target_on_vision_frame(
    frame: Any,
    u: float,
    v: float,
    calib_data: dict[str, Any],
    *,
    detection: dict[str, Any] | None = None,
    probe_z_mm: float | None = None,
    chassis_speed_mm_s: float = 25.0,
    label_prefix: str = "",
    snap_corner: bool | None = None,
) -> tuple[dict[str, Any], dict[str, Any]]:
    """Resolve clicked/object pixel `(u, v)` to `{C}/{V}` 3D XYZ and chassis `dx_mm`."""
    _ensure_project_root_on_path()
    from hand_eye_calibration.visual_penetration_workflow import (
        compute_target_xyz_and_chassis_displacement,
        select_board_target,
    )

    rgbd = build_rgbd_from_vision_frame(frame)
    do_snap = (
        bool(snap_corner)
        if snap_corner is not None
        else bool(detection and detection.get("detected") and not label_prefix)
    )
    sel = select_board_target(
        detection,
        kind="pixel",
        u=float(u),
        v=float(v),
        snap_corner=do_snap,
        snap_radius_px=25.0,
    )
    if not sel["valid"]:
        raise ValueError(f"目标像素无效：{sel.get('reason')}")
    tu, tv = float(sel["u"]), float(sel["v"])
    if label_prefix and sel.get("kind") == "pixel":
        sel["label"] = f"{label_prefix}({tu:.0f},{tv:.0f})"
    calc = compute_target_xyz_and_chassis_displacement(
        tu,
        tv,
        rgbd,
        calib_data,
        xyz_source="ray_plane",
        use_board_plane=bool(sel.get("on_board", False)),
        probe_z_mm=probe_z_mm,
        chassis_speed_mm_s=max(1.0, abs(float(chassis_speed_mm_s))),
    )
    return sel, calc


def solve_board_corner_on_vision_frame(
    frame: Any,
    detection: dict[str, Any],
    calib_data: dict[str, Any],
    row: int,
    col: int,
    *,
    probe_z_mm: float | None = None,
    chassis_speed_mm_s: float = 25.0,
) -> tuple[dict[str, Any], dict[str, Any]]:
    """Resolve calibrated chessboard corner `(row, col)` to `{C}/{V}` 3D XYZ and `dx_mm`."""
    _ensure_project_root_on_path()
    from hand_eye_calibration.visual_penetration_workflow import (
        compute_target_xyz_and_chassis_displacement,
        select_board_target,
    )

    rgbd = build_rgbd_from_vision_frame(frame)
    sel = select_board_target(detection, kind="corner", row=int(row), col=int(col))
    if not sel["valid"]:
        raise ValueError(f"标定板角点无效 ({row},{col})：{sel.get('reason')}")
    calc = compute_target_xyz_and_chassis_displacement(
        float(sel["u"]),
        float(sel["v"]),
        rgbd,
        calib_data,
        xyz_source="ray_plane",
        use_board_plane=True,
        probe_z_mm=probe_z_mm,
        chassis_speed_mm_s=max(1.0, abs(float(chassis_speed_mm_s))),
    )
    return sel, calc


def _resolve_d455f_path(raw_path: str, *, d455f_root: Path | None = None) -> Path:
    path = Path(str(raw_path or "").strip()).expanduser()
    if path.is_absolute():
        return path
    root = d455f_root or DEFAULT_D455F_ROOT
    return (root / path).resolve()


def _load_d455f_v2(d455f_root: Path | None = None):
    root = Path(d455f_root or DEFAULT_D455F_ROOT)
    root_str = str(root)
    if root.is_dir() and root_str not in sys.path:
        sys.path.insert(0, root_str)
    from d455f.v2.session import MeasurementSession, STATUS_TEXT as REMOTE_STATUS_TEXT
    from d455f.v2.storage import MeasurementWriter

    STATUS_TEXT.update(REMOTE_STATUS_TEXT)
    return MeasurementSession, MeasurementWriter


def summarize_instances(instances: list[dict[str, Any]]) -> list[dict[str, Any]]:
    """提取用于联动快照记录的精简石块尺寸摘要列表。"""
    summary: list[dict[str, Any]] = []
    for item in instances or ():
        summary.append(
            {
                "display_id": item.get("display_id"),
                "class_name": item.get("class_name"),
                "confidence": item.get("confidence"),
                "length_mm": item.get("length_mm"),
                "width_mm": item.get("width_mm"),
                "height_mm": item.get("height_mm"),
                "surface_area_cm2": item.get("surface_area_cm2"),
                "depth_coverage_percent": item.get("depth_coverage_percent"),
                "dimension_status": item.get("dimension_status"),
            }
        )
    return summary


class VisionBridgeController(QObject):
    """在 Qt 主线程与 D455F v2 异步识别/保存线程之间传递帧与联动快照。"""

    running_changed = Signal(bool)
    status_changed = Signal(str, bool)
    device_info_changed = Signal(str)
    telemetry_changed = Signal(str)
    reference_changed = Signal(str, bool)
    rgb_frame_ready = Signal(object)
    result_frame_ready = Signal(object)
    sample_saved = Signal(str, object)
    sample_save_completed = Signal(dict)
    closed_idle = Signal()

    def __init__(
        self,
        parent=None,
        *,
        d455f_root: Path | None = None,
        session_factory: Callable[[dict], Any] | None = None,
        writer_factory: Callable[[Any], Any] | None = None,
    ) -> None:
        super().__init__(parent)
        self._d455f_root = d455f_root or DEFAULT_D455F_ROOT
        self._session_factory = session_factory
        self._writer_factory = writer_factory

        self.session: Any = None
        self.writer: Any = None
        self.writer_events: queue.SimpleQueue = queue.SimpleQueue()
        self._pending_lock = threading.Lock()
        self._pending_snapshots: dict[str, dict[str, Any]] = {}
        self._save_req_seq = itertools.count(1)
        self.last_save_request_id: str | None = None

        self._running = False
        self._closing = False
        self._sequence: int | None = None
        self._last_stats_at = 0.0
        self._last_fresh = False

        self._poll_timer = QTimer(self)
        self._poll_timer.setInterval(30)
        self._poll_timer.timeout.connect(self._tick)

    @property
    def is_running(self) -> bool:
        return bool(
            self.session is not None and not self.session.closed.is_set()
        )

    def is_busy(self) -> bool:
        session_alive = self.session is not None and not self.session.closed.is_set()
        writer_alive = self.writer is not None and not self.writer.closed.is_set()
        return bool(session_alive or writer_alive)

    def start_recognition(self, ui_config: dict[str, Any]) -> bool:
        if self.is_running:
            return False
        self._closing = False

        raw_model = str(ui_config.get("model") or default_model_path()).strip()
        raw_output = str(ui_config.get("output") or default_output_dir()).strip()
        model_path = _resolve_d455f_path(raw_model, d455f_root=self._d455f_root)
        output_path = _resolve_d455f_path(raw_output, d455f_root=self._d455f_root)

        if self._session_factory is None and not model_path.is_file():
            self.status_changed.emit(f"石块分割模型不存在：{model_path}", True)
            return False

        if self._session_factory is not None:
            session_cls = self._session_factory
            writer_cls = self._writer_factory
        else:
            try:
                session_cls, remote_writer_cls = _load_d455f_v2(self._d455f_root)
            except Exception as exc:
                self.status_changed.emit(f"加载 D455F v2 模块失败: {exc}", True)
                return False
            writer_cls = self._writer_factory or remote_writer_cls

        if self.writer is None or self.writer.closed.is_set():
            self.writer_events = queue.SimpleQueue()
            if writer_cls is not None:
                self.writer = writer_cls(self.writer_events)

        config = {
            "model": str(model_path),
            "device": str(ui_config.get("device", "0")),
            "serial": str(ui_config.get("serial", "")),
            "width": int(ui_config.get("width", 1280)),
            "height": int(ui_config.get("height", 720)),
            "fps": int(ui_config.get("fps", 30)),
            "imgsz": int(ui_config.get("imgsz", 640)),
            "conf": float(ui_config.get("conf", 0.50)),
            "emitter": str(ui_config.get("emitter", "unchanged")),
            "min_coverage": float(ui_config.get("min_coverage", 0.50)),
            "plane_tolerance_mm": float(ui_config.get("plane_tolerance_mm", 4.0)),
            "max_pair_ms": float(ui_config.get("max_pair_ms", 35.0)),
            "warmup": float(ui_config.get("warmup", 3.0)),
            "sparse_enhancement": bool(ui_config.get("sparse_enhancement", True)),
            "near_range": bool(ui_config.get("near_range", False)),
            "output": str(output_path),
        }

        self._sequence = None
        self._last_stats_at = 0.0
        self._last_fresh = False
        self.session = session_cls(config)
        self.session.start()
        self._running = True
        self.running_changed.emit(True)
        self.status_changed.emit("正在加载石块分割模型并启动 D455F 相机…", False)
        if not self._poll_timer.isActive():
            self._poll_timer.start()
        return True

    def stop_recognition(self) -> None:
        if self.session is not None and not self.session.closed.is_set():
            self.session.stop()
            self.status_changed.emit("正在停止识别、恢复相机参数并释放 D455F…", False)
            if not self._poll_timer.isActive():
                self._poll_timer.start()

    def set_reference_roi(self, roi: tuple[int, int, int, int] | None) -> None:
        if self.session is not None:
            self.session.set_reference_roi(roi)
        if roi is None:
            self.status_changed.emit("已恢复自动支撑面拟合（石块周围非目标区域）", False)
        else:
            self.status_changed.emit("已框选支撑基准区域，正在拟合平面…", False)

    def has_fresh_frame(self, max_age_s: float = 1.0) -> bool:
        if not self.is_running:
            return False
        frame = self.session.read()
        return bool(frame is not None and (time.perf_counter() - float(frame.finished)) <= max_age_s)

    def save_current_group(
        self,
        output_dir: str,
        rover_context: dict[str, Any] | None = None,
        *,
        request_id: str | None = None,
        decision: str = "",
    ) -> bool:
        if self.session is None or self.session.closed.is_set():
            self.status_changed.emit("视觉识别未运行，请先启动 D455F 识别。", True)
            return False
        frame = self.session.read()
        if frame is None or (time.perf_counter() - float(frame.finished)) > 1.0:
            self.status_changed.emit("尚无 1 秒内的新识别帧，暂不能保存当前组。", True)
            return False
        target_text = str(output_dir or "").strip() or default_output_dir()
        target_root = _resolve_d455f_path(target_text, d455f_root=self._d455f_root)

        if self.writer is None or self.writer.closed.is_set():
            if self._writer_factory is not None:
                self.writer = self._writer_factory(self.writer_events)
            else:
                _, writer_cls = _load_d455f_v2(self._d455f_root)
                self.writer = writer_cls(self.writer_events)

        req_id = (
            str(request_id).strip()
            if request_id
            else f"vis_{time.monotonic_ns()}_{next(self._save_req_seq):04d}"
        )
        cfg = dict(getattr(self.session, "config", {}))
        cfg["output"] = str(target_root)
        cfg["save_request_id"] = req_id
        if rover_context is not None:
            cfg["rover_context"] = dict(rover_context)

        pair_info = getattr(frame, "pair_info", None)
        ref_plane = getattr(frame, "reference", None)
        pair_ok = bool(isinstance(pair_info, dict) and pair_info.get("status") == "ok")
        ref_ok = bool(isinstance(ref_plane, dict) and ref_plane.get("rms_mm") is not None)

        pending_entry: dict[str, Any] = {
            "request_id": req_id,
            "output_root": str(target_root),
            "sequence": int(frame.sequence),
            "submitted_mono_ns": time.monotonic_ns(),
            "saved_at": datetime.now().isoformat(timespec="milliseconds"),
            "pair_ok": pair_ok,
            "ref_ok": ref_ok,
            "decision": str(decision or ""),
            "has_rover_context": rover_context is not None,
            "instances_summary": summarize_instances(getattr(frame, "instances", [])),
            "reference_plane": ref_plane,
            "rgbd_pair": pair_info,
            "rover_context": dict(rover_context) if rover_context is not None else {},
        }
        with self._pending_lock:
            self._pending_snapshots[req_id] = pending_entry
        try:
            self.writer.submit(
                target_root,
                frame,
                getattr(self.session, "camera_config", {}),
                getattr(self.session, "model_info", {}),
                cfg,
            )
        except Exception as exc:
            with self._pending_lock:
                self._pending_snapshots.pop(req_id, None)
            self.status_changed.emit(f"保存提交失败：{exc}", True)
            return False

        self.last_save_request_id = req_id
        self.status_changed.emit(
            f"已提交第 #{frame.sequence} 组 [{req_id}]（RGB-D/Mask/尺寸/PLY+NPZ 点云），后台写入中…",
            False,
        )
        if not self._poll_timer.isActive():
            self._poll_timer.start()
        return True

    def _pop_pending_for_saved(
        self, raw_value: Any
    ) -> tuple[str, dict[str, Any] | None, str | None, str]:
        explicit_req_id: str | None = None
        sample_dir = ""
        if isinstance(raw_value, dict):
            req_val = raw_value.get("request_id") or raw_value.get("save_request_id")
            explicit_req_id = str(req_val).strip() if req_val else None
            sample_dir = str(raw_value.get("sample_dir") or raw_value.get("directory") or "")
        elif isinstance(raw_value, (tuple, list)) and len(raw_value) >= 2:
            req_val = raw_value[0]
            explicit_req_id = str(req_val).strip() if req_val else None
            sample_dir = str(raw_value[1])
        else:
            sample_dir = str(raw_value or "")

        if explicit_req_id:
            with self._pending_lock:
                entry = self._pending_snapshots.pop(explicit_req_id, None)
            return sample_dir, entry, explicit_req_id, "event_request_id"

        sample_path = Path(sample_dir) if sample_dir else None
        meta_path = (sample_path / "metadata.json") if sample_path is not None else None
        meta_req_id: str | None = None
        if meta_path is not None and meta_path.is_file():
            try:
                meta = json.loads(meta_path.read_text(encoding="utf-8"))
                settings = meta.get("settings") if isinstance(meta, dict) else None
                raw_id = (
                    (settings.get("save_request_id") if isinstance(settings, dict) else None)
                    or (meta.get("save_request_id") if isinstance(meta, dict) else None)
                )
                if raw_id:
                    meta_req_id = str(raw_id).strip()
            except Exception:
                meta_req_id = None

        if meta_req_id:
            with self._pending_lock:
                entry = self._pending_snapshots.pop(meta_req_id, None)
            return sample_dir, entry, meta_req_id, "metadata_request_id"

        # 仅当 metadata.json 缺失或不含 save_request_id（旧式测试替身）时按输出根目录匹配，禁止跨目录盲目 FIFO 错配
        with self._pending_lock:
            matched_key: str | None = None
            if sample_path is not None:
                expected_root = str(sample_path.parent.parent.resolve())
                for k, v in self._pending_snapshots.items():
                    try:
                        if str(Path(v["output_root"]).resolve()) == expected_root:
                            matched_key = k
                            break
                    except Exception:
                        continue
            if matched_key is None and len(self._pending_snapshots) == 1:
                matched_key = next(iter(self._pending_snapshots))
            entry = self._pending_snapshots.pop(matched_key, None) if matched_key else None
            resolved_id = matched_key
        return sample_dir, entry, resolved_id, ("legacy_fallback" if matched_key else "unmatched")

    def _pop_pending_for_error(self, raw_value: Any) -> tuple[str | None, dict[str, Any] | None, str]:
        req_id: str | None = None
        err_text = ""
        if isinstance(raw_value, dict):
            req_val = raw_value.get("request_id") or raw_value.get("save_request_id")
            req_id = str(req_val).strip() if req_val else None
            err_text = str(raw_value.get("error") or raw_value.get("message") or raw_value)
        elif isinstance(raw_value, (tuple, list)) and len(raw_value) >= 2:
            req_val = raw_value[0]
            req_id = str(req_val).strip() if req_val else None
            err_text = str(raw_value[1])
        else:
            err_text = str(raw_value or "")
            with self._pending_lock:
                for k in self._pending_snapshots:
                    if k in err_text:
                        req_id = k
                        break
        with self._pending_lock:
            if req_id is not None:
                entry = self._pending_snapshots.pop(req_id, None)
                return req_id, entry, err_text
            if len(self._pending_snapshots) == 1:
                only_k = next(iter(self._pending_snapshots))
                entry = self._pending_snapshots.pop(only_k, None)
                return only_k, entry, err_text
        return None, None, err_text

    def request_shutdown(self) -> bool:
        """发起非阻塞视觉会话与后台保存线程关闭；若已全部退出返回 True。"""
        self._closing = True
        if self.session is not None and not self.session.closed.is_set():
            self.session.stop()
        if self.writer is not None and not self.writer.closed.is_set():
            self.writer.close()
        if self.is_busy():
            if not self._poll_timer.isActive():
                self._poll_timer.start()
            return False
        self._poll_timer.stop()
        return True

    def _write_sidecar_snapshot(
        self, saved_dir: str, pending_entry: dict[str, Any] | None
    ) -> str | None:
        if not pending_entry or not pending_entry.get("has_rover_context", True):
            return None
        sample_path = Path(saved_dir)
        # 严格写在 samples/ 同级的 rover_snapshots/ 目录，绝不修改 samples/<id>/ 内已被 sha256.json 校验的文件列表
        snapshot_dir = sample_path.parent.parent / "rover_snapshots"
        snapshot_dir.mkdir(parents=True, exist_ok=True)
        sidecar_path = snapshot_dir / f"{sample_path.name}_rover_context.json"
        payload = {
            "schema": "rover_vision_linked_snapshot_v1",
            "request_id": pending_entry.get("request_id"),
            "sample_id": sample_path.name,
            "sample_dir": str(sample_path),
            **{
                k: v
                for k, v in pending_entry.items()
                if k not in ("has_rover_context", "pair_ok", "ref_ok", "decision", "submitted_mono_ns")
            },
        }
        sidecar_path.write_text(
            json.dumps(payload, ensure_ascii=False, indent=2),
            encoding="utf-8",
        )
        return str(sidecar_path)

    def _tick(self) -> None:
        # 1. 处理后台保存事件（按显式 request_id 精确匹配，杜绝异步乱序或失败导致的 FIFO 错配）
        while not self.writer_events.empty():
            name, value = self.writer_events.get_nowait()
            if name == "saved":
                sample_dir, pending_entry, req_id, matched_by = self._pop_pending_for_saved(value)
                sidecar_path = None
                try:
                    sidecar_path = self._write_sidecar_snapshot(sample_dir, pending_entry)
                except Exception as exc:
                    self.status_changed.emit(
                        f"样本已保存至 {sample_dir}，但联动工况快照写入失败：{exc}",
                        True,
                    )
                sample_name = Path(sample_dir).name if sample_dir else ""
                receipt = {
                    "status": "saved",
                    "request_id": req_id or "",
                    "sample_id": sample_name,
                    "sequence": pending_entry.get("sequence") if pending_entry else None,
                    "pair_ok": pending_entry.get("pair_ok") if pending_entry else None,
                    "ref_ok": pending_entry.get("ref_ok") if pending_entry else None,
                    "decision": pending_entry.get("decision", "") if pending_entry else "",
                    "sample_dir": sample_dir,
                    "sidecar_path": sidecar_path or "",
                    "matched_by": matched_by,
                }
                self.sample_saved.emit(sample_dir, sidecar_path)
                self.sample_save_completed.emit(receipt)
            elif name == "save_error":
                req_id, pending_entry, err_text = self._pop_pending_for_error(value)
                self.status_changed.emit(f"点云/数据保存失败（预览继续）：{err_text}", True)
                self.sample_save_completed.emit(
                    {
                        "status": "save_error",
                        "request_id": req_id or "",
                        "sample_id": "",
                        "sequence": pending_entry.get("sequence") if pending_entry else None,
                        "pair_ok": pending_entry.get("pair_ok") if pending_entry else None,
                        "ref_ok": pending_entry.get("ref_ok") if pending_entry else None,
                        "decision": pending_entry.get("decision", "") if pending_entry else "",
                        "sample_dir": "",
                        "sidecar_path": "",
                        "error": err_text,
                    }
                )

        # 2. 处理会话事件与最新视频帧
        if self.session is not None:
            while not self.session.events.empty():
                name, value = self.session.events.get_nowait()
                if name == "started":
                    cam_name = value.get("camera", {}).get("name", "D455F")
                    dev = value.get("model", {}).get("execution_device", "CUDA")
                    cfg = getattr(self.session, "config", {})
                    self.device_info_changed.emit(
                        f"{cam_name} · {cfg.get('width', 1280)}×{cfg.get('height', 720)} / {cfg.get('fps', 30)} FPS · {dev}"
                    )
                    near_hint = "（近距模式已启用）" if cfg.get("near_range") else ""
                    self.status_changed.emit(
                        f"D455F 识别已启动，按 F8 可保存当前组{near_hint}", False
                    )
                elif name == "error":
                    self.status_changed.emit(f"视觉识别异常：{value}", True)
                else:
                    self.status_changed.emit(str(value), False)

            if self.session.camera is not None and not self._closing:
                raw = self.session.camera.latest.read()
                if raw is not None:
                    self.rgb_frame_ready.emit(raw)

            frame = self.session.read()
            fresh = bool(
                frame is not None
                and (time.perf_counter() - float(frame.finished)) < 1.0
                and not self.session.closed.is_set()
            )
            self._last_fresh = fresh
            if frame is not None and frame.sequence != self._sequence and not self._closing:
                self._sequence = frame.sequence
                self.result_frame_ready.emit(frame)
                reference = getattr(frame, "reference", None)
                if reference:
                    ref_text = (
                        f"支撑面：RMS {reference['rms_mm']:.2f} mm · 支持 {reference['inlier_fraction']:.0%}"
                    )
                    ref_warn = False
                else:
                    ref_text = "未找到可靠支撑面，可框选地面基准；尺寸暂不报数"
                    ref_warn = True
                near = next(
                    (item.get("near_range") for item in frame.instances if item.get("near_range")),
                    None,
                )
                if near:
                    ref_text += (
                        f" ｜ 接近 {near['nominal_minimum_depth_m']:.2f} m 近限，建议拉远至 0.7~1.0 m"
                    )
                    ref_warn = True
                self.reference_changed.emit(ref_text, ref_warn)

            now = time.perf_counter()
            if now - self._last_stats_at >= 0.5:
                stats = self.session.statistics(2)
                rate = stats.get("source", {}).get("rgb", {}).get("fps", 0.0)
                inf_fps = stats.get("inference_fps", 0.0)
                pair = frame.pair_info.get("depth_minus_rgb_ms") if frame else None
                pair_text = f"{pair:+.1f} ms" if pair is not None else "未知"
                self.telemetry_changed.emit(
                    f"RGB源 {rate:.1f} FPS · 识别/尺寸 {inf_fps:.1f} FPS · 帧 #{self._sequence or 0} · 配对差 {pair_text}"
                    + ("" if fresh else " · 等待新帧")
                )
                self._last_stats_at = now

            if self.session.closed.is_set() and self._running:
                self._running = False
                self.running_changed.emit(False)
                if not getattr(self.session, "error", None) and not self._closing:
                    self.status_changed.emit("D455F 识别已停止，相机已释放。", False)
                self.telemetry_changed.emit("相机已释放 · 点击「开始识别」启动 D455F")

        if not self.is_busy():
            self._poll_timer.stop()
            if self._closing:
                self.closed_idle.emit()

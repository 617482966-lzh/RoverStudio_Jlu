# -*- coding: utf-8 -*-
"""月岩 3D 点云坐标投影、地面凸包提取、反投影绘制与帧质量门控模块。

仅只读消费 ``d455f_v1`` 的 ``MeasurementFrame`` 数据结构，绝不修改 ``d455f_v1``
或 ``hand_eye_calibration/data/calib_mount_a.yaml``。

坐标系约定：
- ``{D}``：深度相机坐标系，``MeasurementFrame.geometry.xyz`` 单位为 ``m``；
- ``{C}``：对齐彩色相机光学坐标系（``+X_C`` 右，``+Y_C`` 下，``+Z_C`` 前），单位 ``mm``；
- ``{V}``：探头地面落点坐标系（ROS FLU：``+X_V`` 车前，``+Y_V`` 车左，``+Z_V`` 向上），
  由 ``calib_mount_a.yaml`` 的 ``T_C2V`` 从 ``{C}`` 映射得到，单位 ``mm``；
- ``{B}``：车体几何中心坐标系，叠加已确认偏置 ``(dx_V2B_mm=0.0, dy_V2B_mm=-44.0)``
  由 ``{V}`` 平移得到（探头位于车体中心右侧 44 mm），单位 ``mm``。
"""

from __future__ import annotations

import math
import sys
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import cv2
import numpy as np

PROJECT_ROOT = Path(__file__).resolve().parent.parent
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from hand_eye_calibration.calibration_workflow import load_calib_yaml
from hand_eye_calibration.geometry_utils import (
    CameraIntrinsics,
    invert_se3,
    transform_points,
    validate_se3_transform,
)

DEFAULT_CALIB_YAML_PATH = PROJECT_ROOT / "hand_eye_calibration" / "data" / "calib_mount_a.yaml"
DEFAULT_DX_V2B_MM = 0.0
DEFAULT_DY_V2B_MM = -44.0
DEFAULT_HEIGHT_LIMIT_MM = 140.0


@dataclass
class ProjectedRock:
    """单块可见月岩在 ``{C}/{V}/{B}`` 下的 3D 点云、地面 2D 凸包与相对高度。"""

    index: int
    display_id: int
    class_name: str
    confidence: float
    point_count: int
    points_c_mm: np.ndarray
    points_v_mm: np.ndarray
    points_b_mm: np.ndarray
    hull_v_xy: np.ndarray
    hull_b_xy: np.ndarray
    centroid_v_xy: tuple[float, float] | None
    centroid_b_xy: tuple[float, float] | None
    height_mm: float | None
    height_p98_mm: float | None
    height_v_max_mm: float | None
    height_over_limit: bool
    height_limit_mm: float = DEFAULT_HEIGHT_LIMIT_MM
    depth_coverage_percent: float | None = None
    truncated: bool = False

    def to_dict(self) -> dict[str, Any]:
        return {
            "index": int(self.index),
            "display_id": int(self.display_id),
            "class_name": self.class_name,
            "confidence": float(self.confidence),
            "point_count": int(self.point_count),
            "hull_v_xy": self.hull_v_xy.tolist(),
            "hull_b_xy": self.hull_b_xy.tolist(),
            "centroid_v_xy": list(self.centroid_v_xy) if self.centroid_v_xy is not None else None,
            "centroid_b_xy": list(self.centroid_b_xy) if self.centroid_b_xy is not None else None,
            "height_mm": float(self.height_mm) if self.height_mm is not None else None,
            "height_p98_mm": float(self.height_p98_mm) if self.height_p98_mm is not None else None,
            "height_v_max_mm": float(self.height_v_max_mm) if self.height_v_max_mm is not None else None,
            "height_over_limit": bool(self.height_over_limit),
            "height_limit_mm": float(self.height_limit_mm),
            "depth_coverage_percent": (
                float(self.depth_coverage_percent)
                if self.depth_coverage_percent is not None
                else None
            ),
            "truncated": bool(self.truncated),
        }


@dataclass
class FrameQualityResult:
    """RGB-D 视觉测量帧质量门控结果（不合格时保留首帧并给出重拍原因）。"""

    ok: bool
    decision: str
    should_recapture: bool
    reasons: list[str] = field(default_factory=list)
    pair_ok: bool = False
    pair_status: str = ""
    ref_ok: bool = False
    ref_rms_mm: float | None = None
    ref_inlier_fraction: float | None = None
    truncated_rock_ids: list[int] = field(default_factory=list)
    candidate_depth_coverage: float | None = None
    rock_min_coverage_percent: float | None = None
    retained_first_frame: Any = None

    def to_dict(self) -> dict[str, Any]:
        return {
            "ok": bool(self.ok),
            "decision": self.decision,
            "should_recapture": bool(self.should_recapture),
            "reasons": list(self.reasons),
            "pair_ok": bool(self.pair_ok),
            "pair_status": self.pair_status,
            "ref_ok": bool(self.ref_ok),
            "ref_rms_mm": float(self.ref_rms_mm) if self.ref_rms_mm is not None else None,
            "ref_inlier_fraction": (
                float(self.ref_inlier_fraction)
                if self.ref_inlier_fraction is not None
                else None
            ),
            "truncated_rock_ids": list(self.truncated_rock_ids),
            "candidate_depth_coverage": (
                float(self.candidate_depth_coverage)
                if self.candidate_depth_coverage is not None
                else None
            ),
            "rock_min_coverage_percent": (
                float(self.rock_min_coverage_percent)
                if self.rock_min_coverage_percent is not None
                else None
            ),
            "has_retained_first_frame": self.retained_first_frame is not None,
        }


def load_T_C2V(calib_or_path: dict[str, Any] | str | Path | None = None) -> np.ndarray:
    """读取并校验 4x4 刚体变换矩阵 ``T_C2V``（单位 ``mm``）。"""
    if isinstance(calib_or_path, np.ndarray):
        T = np.asarray(calib_or_path, dtype=np.float64)
        validate_se3_transform(T)
        return T
    if isinstance(calib_or_path, dict) and "T_C2V" in calib_or_path:
        T = np.asarray(calib_or_path["T_C2V"], dtype=np.float64)
        validate_se3_transform(T)
        return T
    path = Path(calib_or_path) if calib_or_path is not None else DEFAULT_CALIB_YAML_PATH
    data = load_calib_yaml(path)
    T = np.asarray(data["T_C2V"], dtype=np.float64)
    validate_se3_transform(T)
    return T


def depth_to_rgb_transform(calibration: dict[str, Any]) -> tuple[np.ndarray, np.ndarray]:
    """提取 ``calibration['extrinsics']['depth_to_rgb']`` -> ``(R_3x3, t_3_m)``。"""
    extrinsics = (calibration or {}).get("extrinsics") or {}
    d2r = extrinsics.get("depth_to_rgb")
    if not isinstance(d2r, dict):
        raise ValueError("MeasurementFrame.calibration 缺少 extrinsics.depth_to_rgb")
    layout = str(d2r.get("rotation_layout", "column-major")).lower()
    if layout not in ("column-major", "row-major"):
        raise ValueError(f"不支持的 depth_to_rgb 旋转布局: {layout!r}")
    order = "F" if layout == "column-major" else "C"
    rot_raw = np.asarray(d2r["rotation"], dtype=np.float64)
    if rot_raw.size != 9:
        raise ValueError(f"depth_to_rgb.rotation 元素数应为 9，收到 {rot_raw.size}")
    R = rot_raw.reshape((3, 3), order=order)
    t_m = np.asarray(d2r["translation_m"], dtype=np.float64).reshape(3)
    if not (np.all(np.isfinite(R)) and np.all(np.isfinite(t_m))):
        raise ValueError("depth_to_rgb 包含非有限外参数值")
    return R, t_m


def extract_rgb_camera_intrinsics(
    frame_or_calib: Any,
    *,
    image_shape: tuple[int, int] | None = None,
) -> CameraIntrinsics:
    """从 ``MeasurementFrame``、``calibration`` 字典或 ``CameraIntrinsics`` 提取彩色内参。"""
    if isinstance(frame_or_calib, CameraIntrinsics):
        return frame_or_calib

    h_hint = int(image_shape[0]) if image_shape is not None else None
    w_hint = int(image_shape[1]) if image_shape is not None else None
    if image_shape is None:
        rgb = getattr(frame_or_calib, "rgb", None)
        if isinstance(rgb, np.ndarray) and rgb.ndim >= 2:
            h_hint, w_hint = int(rgb.shape[0]), int(rgb.shape[1])

    calib = getattr(frame_or_calib, "calibration", None)
    if calib is None and isinstance(frame_or_calib, dict):
        calib = frame_or_calib

    if isinstance(calib, dict):
        rgb_prof = ((calib.get("profiles") or {}).get("rgb")) if "profiles" in calib else None
        if isinstance(rgb_prof, dict) and isinstance(rgb_prof.get("intrinsics"), dict):
            intr = rgb_prof["intrinsics"]
            pw = int(rgb_prof.get("width") or w_hint or 1280)
            ph = int(rgb_prof.get("height") or h_hint or 720)
            tw = int(w_hint or pw)
            th = int(h_hint or ph)
            sx = (tw / pw) if pw > 0 else 1.0
            sy = (th / ph) if ph > 0 else 1.0
            raw_c = tuple(float(c) for c in (intr.get("coefficients") or intr.get("coeffs") or ()))
            coeffs = (raw_c + (0.0,) * 5)[:5]
            return CameraIntrinsics(
                width=tw,
                height=th,
                fx=float(intr["fx"]) * sx,
                fy=float(intr["fy"]) * sy,
                cx=float(intr.get("ppx", intr.get("cx", tw * 0.5))) * sx,
                cy=float(intr.get("ppy", intr.get("cy", th * 0.5))) * sy,
                model=str(intr.get("distortion_model", "pinhole")),
                coeffs=coeffs,
                depth_scale=float(calib.get("depth_scale", 0.001) or 0.001),
            )
        if "fx" in calib and "fy" in calib:
            tw = int(w_hint or calib.get("width") or 1280)
            th = int(h_hint or calib.get("height") or 720)
            raw_c = tuple(float(c) for c in (calib.get("coefficients") or calib.get("coeffs") or ()))
            return CameraIntrinsics(
                width=tw,
                height=th,
                fx=float(calib["fx"]),
                fy=float(calib["fy"]),
                cx=float(calib.get("ppx", calib.get("cx", tw * 0.5))),
                cy=float(calib.get("ppy", calib.get("cy", th * 0.5))),
                model=str(calib.get("distortion_model", calib.get("model", "pinhole"))),
                coeffs=(raw_c + (0.0,) * 5)[:5],
            )

    intr_attr = getattr(frame_or_calib, "intrinsics", None)
    if intr_attr is not None:
        return extract_rgb_camera_intrinsics(intr_attr, image_shape=(h_hint, w_hint) if h_hint and w_hint else None)

    raise ValueError("无法从输入帧或标定结构中提取彩色相机内参")


def compute_2d_convex_hull(xy_mm: np.ndarray) -> np.ndarray:
    """计算地面 XY 2D 点集的凸包顶点（逆时针/OpenCV 标准有序轮廓 ``(M, 2)``）。"""
    pts = np.asarray(xy_mm, dtype=np.float64).reshape(-1, 2)
    pts = pts[np.all(np.isfinite(pts), axis=1)]
    if len(pts) == 0:
        return np.empty((0, 2), dtype=np.float64)
    if len(pts) < 3:
        return np.unique(pts, axis=0).astype(np.float64)
    hull = cv2.convexHull(pts.astype(np.float32).reshape(-1, 1, 2))
    return hull.reshape(-1, 2).astype(np.float64)


def _compute_relative_heights_mm(
    pts_d_m: np.ndarray,
    pts_v_mm: np.ndarray,
    reference: dict[str, Any] | None,
    *,
    use_reference_plane: bool,
) -> np.ndarray:
    if use_reference_plane and isinstance(reference, dict):
        if reference.get("depth_to_support") is not None:
            T_sup = np.asarray(reference["depth_to_support"], dtype=np.float64)
            if T_sup.shape == (4, 4) and np.all(np.isfinite(T_sup)):
                return ((pts_d_m @ T_sup[:3, :3].T + T_sup[:3, 3])[:, 2]) * 1000.0
        if reference.get("normal_xyz") is not None and reference.get("offset_m") is not None:
            normal = np.asarray(reference["normal_xyz"], dtype=np.float64).reshape(3)
            norm = float(np.linalg.norm(normal))
            offset_m = float(reference["offset_m"])
            if norm > 1e-9 and np.all(np.isfinite(normal)) and math.isfinite(offset_m):
                return ((pts_d_m @ normal + offset_m) / norm) * 1000.0
    return pts_v_mm[:, 2].astype(np.float64)


def _infer_frame_image_shape(frame: Any) -> tuple[int, int] | None:
    for attr in ("rgb", "overlay"):
        arr = getattr(frame, attr, None)
        if isinstance(arr, np.ndarray) and arr.ndim >= 2:
            return int(arr.shape[0]), int(arr.shape[1])
    masks = getattr(frame, "masks", None)
    if isinstance(masks, np.ndarray) and masks.ndim == 3:
        return int(masks.shape[1]), int(masks.shape[2])
    calib = getattr(frame, "calibration", None)
    if isinstance(calib, dict):
        rgb_prof = (calib.get("profiles") or {}).get("rgb") or {}
        if rgb_prof.get("height") and rgb_prof.get("width"):
            return int(rgb_prof["height"]), int(rgb_prof["width"])
    geom = getattr(frame, "geometry", None)
    xyz = getattr(geom, "xyz", None)
    if isinstance(xyz, np.ndarray) and xyz.ndim >= 2:
        return int(xyz.shape[0]), int(xyz.shape[1])
    return None


def project_rocks_from_frame(
    frame: Any,
    T_C2V: np.ndarray | dict[str, Any] | str | Path | None = None,
    *,
    dx_V2B_mm: float = DEFAULT_DX_V2B_MM,
    dy_V2B_mm: float = DEFAULT_DY_V2B_MM,
    height_limit_mm: float = DEFAULT_HEIGHT_LIMIT_MM,
    use_reference_plane: bool = True,
) -> list[ProjectedRock]:
    """从 ``MeasurementFrame`` 提取可见月岩 3D 点云，完成 ``{D}->{C}->{V}->{B}`` 变换。"""
    T = load_T_C2V(T_C2V)
    geom = getattr(frame, "geometry", None)
    if geom is None:
        raise ValueError("MeasurementFrame 缺少 geometry 数据")
    calibration = getattr(frame, "calibration", None)
    if not isinstance(calibration, dict):
        raise ValueError("MeasurementFrame 缺少 calibration 字典")

    R_d2c, t_d2c_m = depth_to_rgb_transform(calibration)
    xyz_flat = np.asarray(geom.xyz, dtype=np.float64).reshape(-1, 3)
    labels_flat = np.asarray(geom.labels).reshape(-1)
    visible_flat = np.asarray(geom.visible, dtype=bool).reshape(-1)
    valid_flat = np.asarray(geom.valid, dtype=bool).reshape(-1)
    if not (len(xyz_flat) == len(labels_flat) == len(visible_flat) == len(valid_flat)):
        raise ValueError("frame.geometry 各字段长度不一致")

    instances = list(getattr(frame, "instances", None) or [])
    masks = getattr(frame, "masks", None)
    if instances:
        count = len(instances)
    elif isinstance(masks, np.ndarray) and masks.ndim == 3:
        count = int(masks.shape[0])
    else:
        max_lbl = int(np.max(labels_flat)) if labels_flat.size else 0
        count = max_lbl

    base_ok = visible_flat & valid_flat & np.all(np.isfinite(xyz_flat), axis=1)
    reference = getattr(frame, "reference", None)
    offset_v2b = np.array([float(dx_V2B_mm), float(dy_V2B_mm), 0.0], dtype=np.float64)

    projected: list[ProjectedRock] = []
    for i in range(count):
        inst = instances[i] if i < len(instances) and isinstance(instances[i], dict) else {}
        display_id = int(inst.get("display_id", i + 1))
        class_name = str(inst.get("class_name", "rock"))
        confidence = float(inst.get("confidence", 0.0) or 0.0)
        cov_pct = inst.get("depth_coverage_percent")
        cov_val = float(cov_pct) if cov_pct is not None else None

        mask_trunc = False
        if isinstance(masks, np.ndarray) and masks.ndim == 3 and i < masks.shape[0]:
            m = np.asarray(masks[i], dtype=bool)
            if m.shape[0] > 0 and m.shape[1] > 0:
                mask_trunc = bool(m[0].any() or m[-1].any() or m[:, 0].any() or m[:, -1].any())
        truncated = bool(mask_trunc or inst.get("dimension_status") == "truncated")

        sel = base_ok & (labels_flat == (i + 1))
        pts_d_m = xyz_flat[sel]
        if len(pts_d_m) == 0:
            empty_3 = np.empty((0, 3), dtype=np.float64)
            empty_2 = np.empty((0, 2), dtype=np.float64)
            projected.append(
                ProjectedRock(
                    index=i,
                    display_id=display_id,
                    class_name=class_name,
                    confidence=confidence,
                    point_count=0,
                    points_c_mm=empty_3,
                    points_v_mm=empty_3.copy(),
                    points_b_mm=empty_3.copy(),
                    hull_v_xy=empty_2,
                    hull_b_xy=empty_2.copy(),
                    centroid_v_xy=None,
                    centroid_b_xy=None,
                    height_mm=None,
                    height_p98_mm=None,
                    height_v_max_mm=None,
                    height_over_limit=False,
                    height_limit_mm=float(height_limit_mm),
                    depth_coverage_percent=cov_val,
                    truncated=truncated,
                )
            )
            continue

        # {D}(m) -> {C}(mm) -> {V}(mm) -> {B}(mm)
        pts_c_mm = (pts_d_m @ R_d2c.T + t_d2c_m) * 1000.0
        pts_v_mm = transform_points(T, pts_c_mm)
        pts_b_mm = pts_v_mm + offset_v2b

        hull_v_xy = compute_2d_convex_hull(pts_v_mm[:, :2])
        hull_b_xy = hull_v_xy + offset_v2b[:2]

        centroid_v = (float(np.mean(pts_v_mm[:, 0])), float(np.mean(pts_v_mm[:, 1])))
        centroid_b = (float(np.mean(pts_b_mm[:, 0])), float(np.mean(pts_b_mm[:, 1])))

        z_rel_mm = _compute_relative_heights_mm(
            pts_d_m, pts_v_mm, reference, use_reference_plane=use_reference_plane
        )
        height_mm = max(0.0, float(np.max(z_rel_mm)))
        height_p98_mm = max(0.0, float(np.percentile(z_rel_mm, 98.0)))
        height_v_max_mm = float(np.max(pts_v_mm[:, 2]))

        projected.append(
            ProjectedRock(
                index=i,
                display_id=display_id,
                class_name=class_name,
                confidence=confidence,
                point_count=int(len(pts_d_m)),
                points_c_mm=pts_c_mm,
                points_v_mm=pts_v_mm,
                points_b_mm=pts_b_mm,
                hull_v_xy=hull_v_xy,
                hull_b_xy=hull_b_xy,
                centroid_v_xy=centroid_v,
                centroid_b_xy=centroid_b,
                height_mm=height_mm,
                height_p98_mm=height_p98_mm,
                height_v_max_mm=height_v_max_mm,
                height_over_limit=bool(height_mm >= float(height_limit_mm)),
                height_limit_mm=float(height_limit_mm),
                depth_coverage_percent=cov_val,
                truncated=truncated,
            )
        )
    return projected


def project_ground_circle_to_pixels(
    center_v_xy_mm: tuple[float, float],
    radius_mm: float,
    T_C2V: np.ndarray | dict[str, Any] | str | Path | None,
    intrinsics: CameraIntrinsics | Any,
    *,
    z_v_mm: float = 0.0,
    num_samples: int = 72,
    image_shape: tuple[int, int] | None = None,
    clip_to_image: bool = False,
) -> np.ndarray:
    """将 ``{V}`` 系地面保护圆 ``(cx, cy, R)`` 反投影为彩色图像像素点集 ``(K, 2)``。"""
    r_mm = float(radius_mm)
    n_pts = int(num_samples)
    if not math.isfinite(r_mm) or r_mm <= 0.0:
        raise ValueError(f"radius_mm 必须 > 0，收到 {radius_mm}")
    if n_pts < 3:
        raise ValueError(f"num_samples 必须 >= 3，收到 {num_samples}")

    T = load_T_C2V(T_C2V)
    T_V2C = invert_se3(T)
    intr = extract_rgb_camera_intrinsics(intrinsics, image_shape=image_shape)

    cx, cy = float(center_v_xy_mm[0]), float(center_v_xy_mm[1])
    angles = np.linspace(0.0, 2.0 * math.pi, n_pts, endpoint=False)
    pts_v = np.column_stack(
        [
            cx + r_mm * np.cos(angles),
            cy + r_mm * np.sin(angles),
            np.full(n_pts, float(z_v_mm), dtype=np.float64),
        ]
    )
    pts_c = transform_points(T_V2C, pts_v)
    in_front = np.isfinite(pts_c[:, 2]) & (pts_c[:, 2] > 1.0)
    if not np.any(in_front):
        return np.empty((0, 2), dtype=np.float64)

    rvec = np.zeros((3, 1), dtype=np.float64)
    tvec = np.zeros((3, 1), dtype=np.float64)
    img_pts, _ = cv2.projectPoints(
        pts_c[in_front].reshape(-1, 1, 3),
        rvec,
        tvec,
        intr.camera_matrix(),
        intr.dist_coeffs(),
    )
    uv = img_pts.reshape(-1, 2).astype(np.float64)
    if clip_to_image:
        h, w = image_shape if image_shape is not None else (intr.height, intr.width)
        inside = (uv[:, 0] >= 0.0) & (uv[:, 0] < float(w)) & (uv[:, 1] >= 0.0) & (uv[:, 1] < float(h))
        uv = uv[inside]
    return uv


def draw_ground_protection_circle(
    image: np.ndarray,
    center_v_xy_mm: tuple[float, float],
    radius_mm: float,
    T_C2V: np.ndarray | dict[str, Any] | str | Path | None,
    intrinsics: CameraIntrinsics | Any,
    *,
    color: tuple[int, int, int] = (0, 215, 255),
    thickness: int = 2,
    z_v_mm: float = 0.0,
    num_samples: int = 72,
    fill_alpha: float = 0.0,
) -> tuple[np.ndarray, np.ndarray]:
    """在图像上绘制地面保护圆反投影闭合多边形，返回 ``(canvas, uv_pixels)``。"""
    canvas = np.asarray(image).copy()
    uv = project_ground_circle_to_pixels(
        center_v_xy_mm,
        radius_mm,
        T_C2V,
        intrinsics,
        z_v_mm=z_v_mm,
        num_samples=num_samples,
        image_shape=canvas.shape[:2],
        clip_to_image=False,
    )
    if len(uv) >= 3:
        poly = np.round(uv).astype(np.int32).reshape(-1, 1, 2)
        if fill_alpha > 0.0:
            overlay = canvas.copy()
            cv2.fillPoly(overlay, [poly], color)
            a = min(1.0, max(0.0, float(fill_alpha)))
            canvas = cv2.addWeighted(overlay, a, canvas, 1.0 - a, 0.0)
        cv2.polylines(canvas, [poly], isClosed=True, color=color, thickness=int(thickness), lineType=cv2.LINE_AA)
    elif len(uv) >= 1:
        for pt in uv:
            cv2.circle(canvas, (int(round(pt[0])), int(round(pt[1]))), 2, color, -1)
    return canvas, uv


def _build_rgb_valid_depth_map(frame: Any, height: int, width: int) -> np.ndarray | None:
    geom = getattr(frame, "geometry", None)
    if geom is not None and hasattr(geom, "visible") and hasattr(geom, "valid"):
        vis = np.asarray(geom.visible, dtype=bool).reshape(-1)
        val = np.asarray(geom.valid, dtype=bool).reshape(-1)
        rgb_idx = getattr(geom, "rgb_indices", None)
        if rgb_idx is not None:
            idx = np.asarray(rgb_idx, dtype=np.int64).reshape(-1)
            n = min(len(vis), len(val), len(idx))
            good = vis[:n] & val[:n] & (idx[:n] >= 0) & (idx[:n] < height * width)
            flat = np.zeros(height * width, dtype=bool)
            flat[idx[:n][good]] = True
            return flat.reshape(height, width)

    depth_mm = getattr(frame, "depth_mm", None)
    if isinstance(depth_mm, np.ndarray) and depth_mm.shape == (height, width):
        arr = np.asarray(depth_mm, dtype=np.float64)
        return np.isfinite(arr) & (arr >= 150.0) & (arr <= 5000.0)

    depth = getattr(frame, "depth", None)
    if isinstance(depth, np.ndarray) and depth.ndim == 2:
        arr = np.asarray(depth, dtype=np.float64)
        valid = np.isfinite(arr) & (arr > 0.0)
        if arr.shape != (height, width):
            valid_u8 = cv2.resize(valid.astype(np.uint8), (width, height), interpolation=cv2.INTER_NEAREST)
            return valid_u8 > 0
        return valid
    return None


def assess_frame_quality(
    frame: Any,
    target_v_xy: tuple[float, float] | None = None,
    *,
    T_C2V: np.ndarray | dict[str, Any] | str | Path | None = None,
    first_frame: Any = None,
    candidate_radius_mm: float = 80.0,
    min_candidate_coverage: float = 0.50,
    min_rock_coverage_pct: float = 50.0,
    max_ref_rms_mm: float = 6.0,
    min_ref_inlier_fraction: float = 0.25,
    border_margin_px: int = 1,
) -> FrameQualityResult:
    """检查 RGB-D 配对同步、支撑基准面、目标边缘截断与候选区深度覆盖率。

    不合格时返回具体重拍原因，并通过 ``retained_first_frame`` 始终保留首帧。
    """
    retained = first_frame if first_frame is not None else frame
    reasons: list[str] = []

    if frame is None:
        return FrameQualityResult(
            ok=False,
            decision="recapture",
            should_recapture=True,
            reasons=["frame_missing"],
            retained_first_frame=retained,
        )

    # 1. RGB-D 配对时差状态检查
    pair_info = getattr(frame, "pair_info", None)
    pair_status = str(pair_info.get("status", "missing")) if isinstance(pair_info, dict) else "missing"
    pair_ok = pair_status == "ok"
    if not pair_ok:
        reasons.append(f"pair_status_not_ok:{pair_status}")

    # 2. 支撑基准面有效性检查
    reference = getattr(frame, "reference", None)
    ref_rms: float | None = None
    ref_frac: float | None = None
    ref_ok = False
    if not isinstance(reference, dict):
        reasons.append("reference_plane_missing")
    else:
        try:
            ref_rms = float(reference["rms_mm"])
            ref_frac = float(reference["inlier_fraction"])
            if (
                math.isfinite(ref_rms)
                and math.isfinite(ref_frac)
                and ref_rms <= float(max_ref_rms_mm)
                and ref_frac >= float(min_ref_inlier_fraction)
            ):
                ref_ok = True
            else:
                reasons.append(
                    f"reference_plane_unreliable(rms={ref_rms:.2f}mm,inlier={ref_frac:.2f})"
                )
        except (KeyError, TypeError, ValueError):
            reasons.append("reference_plane_malformed")

    # 3. 边缘截断与检测目标深度覆盖率检查
    img_shape = _infer_frame_image_shape(frame)
    masks = getattr(frame, "masks", None)
    instances = list(getattr(frame, "instances", None) or [])
    truncated_ids: list[int] = []
    rock_covs: list[float] = []
    margin = max(1, int(border_margin_px))

    if isinstance(masks, np.ndarray) and masks.ndim == 3:
        _, mh, mw = masks.shape
        for idx in range(masks.shape[0]):
            m = np.asarray(masks[idx], dtype=bool)
            inst = instances[idx] if idx < len(instances) and isinstance(instances[idx], dict) else {}
            disp_id = int(inst.get("display_id", idx + 1))
            edge_hit = bool(
                mh > 0
                and mw > 0
                and (
                    m[:margin, :].any()
                    or m[max(0, mh - margin) :, :].any()
                    or m[:, :margin].any()
                    or m[:, max(0, mw - margin) :].any()
                )
            )
            if edge_hit or inst.get("dimension_status") == "truncated":
                truncated_ids.append(disp_id)

    for idx, inst in enumerate(instances):
        if not isinstance(inst, dict):
            continue
        disp_id = int(inst.get("display_id", idx + 1))
        if inst.get("dimension_status") == "truncated" and disp_id not in truncated_ids:
            truncated_ids.append(disp_id)
        cov = inst.get("depth_coverage_percent")
        if cov is not None and math.isfinite(float(cov)):
            rock_covs.append(float(cov))

    if truncated_ids:
        reasons.append(f"rock_truncated_at_edge:{truncated_ids}")

    min_rock_cov = min(rock_covs) if rock_covs else None
    if rock_covs and min_rock_cov is not None and min_rock_cov < float(min_rock_coverage_pct):
        reasons.append(
            f"rock_depth_coverage_low:{min_rock_cov:.1f}%<{float(min_rock_coverage_pct):.1f}%"
        )
    elif any(
        isinstance(inst, dict) and inst.get("dimension_status") == "insufficient_depth"
        for inst in instances
    ):
        reasons.append("rock_depth_coverage_low:insufficient_depth")

    # 4. 候选区（指定地面落点保护圆，或无指定落点时的画面中央工作区）深度覆盖率检查
    candidate_cov: float | None = None
    if img_shape is not None:
        h, w = img_shape
        depth_ok_2d = _build_rgb_valid_depth_map(frame, h, w)
        if depth_ok_2d is None:
            reasons.append("depth_map_unavailable")
        elif target_v_xy is not None:
            try:
                uv = project_ground_circle_to_pixels(
                    target_v_xy,
                    candidate_radius_mm,
                    T_C2V,
                    frame,
                    image_shape=(h, w),
                    clip_to_image=False,
                )
            except Exception as exc:
                uv = np.empty((0, 2), dtype=np.float64)
                reasons.append(f"candidate_projection_failed:{exc}")
            if len(uv) >= 3:
                roi_mask = np.zeros((h, w), dtype=np.uint8)
                poly = np.round(uv).astype(np.int32).reshape(-1, 1, 2)
                cv2.fillPoly(roi_mask, [poly], 1)
                roi_bool = roi_mask > 0
                pixel_count = int(np.sum(roi_bool))
                if pixel_count < 16:
                    candidate_cov = 0.0
                    reasons.append("candidate_target_out_of_fov")
                else:
                    candidate_cov = float(np.mean(depth_ok_2d[roi_bool]))
                    if candidate_cov < float(min_candidate_coverage):
                        reasons.append(
                            f"candidate_depth_coverage_low:{candidate_cov:.3f}<{float(min_candidate_coverage):.3f}"
                        )
            elif not any(r.startswith("candidate_projection_failed:") for r in reasons):
                candidate_cov = 0.0
                reasons.append("candidate_target_out_of_fov")
        else:
            y0, y1 = int(0.15 * h), max(int(0.15 * h) + 1, int(0.85 * h))
            x0, x1 = int(0.15 * w), max(int(0.15 * w) + 1, int(0.85 * w))
            candidate_cov = float(np.mean(depth_ok_2d[y0:y1, x0:x1]))
            if candidate_cov < float(min_candidate_coverage):
                reasons.append(
                    f"candidate_depth_coverage_low:{candidate_cov:.3f}<{float(min_candidate_coverage):.3f}"
                )

    ok = len(reasons) == 0
    return FrameQualityResult(
        ok=ok,
        decision="accept" if ok else "recapture",
        should_recapture=not ok,
        reasons=reasons,
        pair_ok=pair_ok,
        pair_status=pair_status,
        ref_ok=ref_ok,
        ref_rms_mm=ref_rms,
        ref_inlier_fraction=ref_frac,
        truncated_rock_ids=truncated_ids,
        candidate_depth_coverage=candidate_cov,
        rock_min_coverage_percent=min_rock_cov,
        retained_first_frame=retained,
    )


class FrameQualityGate:
    """有状态帧质量门控器：跨重拍循环始终锁定并保留首帧。"""

    def __init__(self) -> None:
        self.first_frame: Any = None
        self.attempts: int = 0

    def reset(self) -> None:
        self.first_frame = None
        self.attempts = 0

    def evaluate(
        self,
        frame: Any,
        target_v_xy: tuple[float, float] | None = None,
        **kwargs,
    ) -> FrameQualityResult:
        if self.first_frame is None and frame is not None:
            self.first_frame = frame
        self.attempts += 1
        return assess_frame_quality(
            frame,
            target_v_xy=target_v_xy,
            first_frame=self.first_frame,
            **kwargs,
        )

# -*- coding: utf-8 -*-
"""Geometry, OpenCV 4/5 ChArUco normalization, depth sampling, and SE(3) utilities.

All distances are in millimeters (mm) unless explicitly suffixed otherwise.
Camera optical frame {C}: +X_C right, +Y_C down, +Z_C forward.
Vehicle / penetrometer frame {V} (ROS FLU): +X_V forward, +Y_V left, +Z_V up,
with origin O_V at ground contact point of penetrometer tip (Z_V = 0).
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any

import cv2
import numpy as np


@dataclass(frozen=True)
class CameraIntrinsics:
    """Color-aligned pinhole camera intrinsics."""

    width: int
    height: int
    fx: float
    fy: float
    cx: float
    cy: float
    model: str = "pinhole"
    coeffs: tuple[float, float, float, float, float] = (0.0, 0.0, 0.0, 0.0, 0.0)
    depth_scale: float = 0.001

    def camera_matrix(self) -> np.ndarray:
        return np.array(
            [
                [self.fx, 0.0, self.cx],
                [0.0, self.fy, self.cy],
                [0.0, 0.0, 1.0],
            ],
            dtype=np.float64,
        )

    def dist_coeffs(self) -> np.ndarray:
        return np.asarray(self.coeffs, dtype=np.float64).reshape(-1, 1)

    def to_dict(self) -> dict[str, Any]:
        return {
            "width": int(self.width),
            "height": int(self.height),
            "fx": float(self.fx),
            "fy": float(self.fy),
            "cx": float(self.cx),
            "cy": float(self.cy),
            "model": str(self.model),
            "coeffs": [float(c) for c in self.coeffs],
            "depth_scale": float(self.depth_scale),
        }

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> "CameraIntrinsics":
        raw_coeffs = tuple(float(c) for c in data.get("coeffs", (0.0, 0.0, 0.0, 0.0, 0.0)))
        if len(raw_coeffs) < 5:
            raw_coeffs = raw_coeffs + (0.0,) * (5 - len(raw_coeffs))
        return cls(
            width=int(data["width"]),
            height=int(data["height"]),
            fx=float(data["fx"]),
            fy=float(data["fy"]),
            cx=float(data["cx"]),
            cy=float(data["cy"]),
            model=str(data.get("model", "pinhole")),
            coeffs=raw_coeffs[:5],
            depth_scale=float(data.get("depth_scale", 0.001)),
        )


def normalize_charuco_output(
    charuco_corners: np.ndarray | None,
    charuco_ids: np.ndarray | None,
) -> tuple[np.ndarray, np.ndarray]:
    """Normalize OpenCV 4.x `(N,1,2)/(N,1)` and OpenCV 5.0 `(N,2)/(N,)` outputs.

    Always returns `(corners_Nx2_float32, ids_N_int32)`.
    """
    if charuco_corners is None or charuco_ids is None:
        return np.empty((0, 2), dtype=np.float32), np.empty((0,), dtype=np.int32)
    corners_arr = np.asarray(charuco_corners, dtype=np.float32)
    ids_arr = np.asarray(charuco_ids, dtype=np.int32).reshape(-1)
    if corners_arr.size == 0 or ids_arr.size == 0:
        return np.empty((0, 2), dtype=np.float32), np.empty((0,), dtype=np.int32)
    corners_2d = corners_arr.reshape(-1, 2)
    n = min(corners_2d.shape[0], ids_arr.shape[0])
    return corners_2d[:n].copy(), ids_arr[:n].copy()


def refine_charuco_corners_subpix(
    image: np.ndarray,
    corners_nx2: np.ndarray,
    win_size: int = 5,
    max_shift_px: float = 2.5,
) -> np.ndarray:
    """Apply `cv2.cornerSubPix` safely to `(N, 2)` ChArUco corners.

    - Handles RGB/BGR or grayscale input.
    - Reshapes for OpenCV 5.0 `cornerSubPix` compatibility.
    - Protects boundary pixels and rejects spurious drifts exceeding `max_shift_px`.
    """
    pts = np.asarray(corners_nx2, dtype=np.float32).reshape(-1, 2)
    if pts.shape[0] == 0:
        return pts.copy()

    if image.ndim == 3:
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    else:
        gray = image

    h, w = gray.shape[:2]
    win = max(2, int(win_size))
    margin = float(win + 1)
    inside = (
        np.isfinite(pts[:, 0])
        & np.isfinite(pts[:, 1])
        & (pts[:, 0] >= margin)
        & (pts[:, 0] <= (w - 1 - margin))
        & (pts[:, 1] >= margin)
        & (pts[:, 1] <= (h - 1 - margin))
    )
    out = pts.copy()
    if not np.any(inside):
        return out

    sub_in = pts[inside].reshape(-1, 1, 2).astype(np.float32)
    criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 40, 1e-4)
    refined = cv2.cornerSubPix(gray, sub_in.copy(), (win, win), (-1, -1), criteria)
    refined_2d = refined.reshape(-1, 2)

    shifts = np.linalg.norm(refined_2d - pts[inside], axis=1)
    keep = np.isfinite(shifts) & (shifts <= float(max_shift_px))
    selected = np.where(inside)[0]
    for idx_local, orig_idx in enumerate(selected):
        if keep[idx_local]:
            out[orig_idx] = refined_2d[idx_local]
    return out


def sample_roi_median_depth_mm(
    depth_mm_img: np.ndarray,
    u: float,
    v: float,
    roi_size: int = 5,
    min_mm: float = 150.0,
    max_mm: float = 2000.0,
    min_valid_pixels: int = 5,
    max_mad_mm: float | None = 15.0,
) -> tuple[float | None, dict[str, Any]]:
    """Sample median depth (mm) inside an odd-sized `roi_size x roi_size` patch.

    Invalid depth filtering strictly enforces `min_mm <= d <= max_mm` (default
    `150.0 <= d <= 2000.0`) and `np.isfinite(d)`, rejecting zeros, NaNs, near-clip
    noise, and distant background spills.
    """
    if depth_mm_img.ndim != 2:
        raise ValueError("depth_mm_img must be a 2D array in millimeters.")
    if roi_size < 1 or roi_size % 2 == 0:
        raise ValueError("roi_size must be a positive odd integer.")

    h, w = depth_mm_img.shape
    cx = int(round(float(u)))
    cy = int(round(float(v)))
    if cx < 0 or cx >= w or cy < 0 or cy >= h:
        return None, {"valid_count": 0, "total_count": 0, "mad_mm": None, "reason": "out_of_bounds"}

    half = roi_size // 2
    x0 = max(0, cx - half)
    x1 = min(w, cx + half + 1)
    y0 = max(0, cy - half)
    y1 = min(h, cy + half + 1)

    patch = np.asarray(depth_mm_img[y0:y1, x0:x1], dtype=np.float64)
    total = int(patch.size)
    mask = np.isfinite(patch) & (patch >= float(min_mm)) & (patch <= float(max_mm))
    valid = patch[mask]
    valid_count = int(valid.size)

    if valid_count < int(min_valid_pixels):
        return None, {
            "valid_count": valid_count,
            "total_count": total,
            "mad_mm": None,
            "reason": "insufficient_valid_depth",
        }

    med = float(np.median(valid))
    mad = float(np.median(np.abs(valid - med)))
    if max_mad_mm is not None and mad > float(max_mad_mm):
        return None, {
            "valid_count": valid_count,
            "total_count": total,
            "mad_mm": mad,
            "reason": "depth_discontinuity_mad_exceeded",
        }

    return med, {
        "valid_count": valid_count,
        "total_count": total,
        "mad_mm": mad,
        "reason": "ok",
    }


def pixel_to_normalized_ray(u: float, v: float, intrinsics: CameraIntrinsics) -> np.ndarray:
    """Return `[x_norm, y_norm, 1.0]` in `{C}` after optional lens undistortion."""
    has_distortion = any(abs(float(c)) > 1e-12 for c in intrinsics.coeffs)
    if has_distortion:
        pts = np.array([[[float(u), float(v)]]], dtype=np.float64)
        undist = cv2.undistortPoints(pts, intrinsics.camera_matrix(), intrinsics.dist_coeffs())
        xn = float(undist[0, 0, 0])
        yn = float(undist[0, 0, 1])
    else:
        xn = (float(u) - intrinsics.cx) / intrinsics.fx
        yn = (float(v) - intrinsics.cy) / intrinsics.fy
    return np.array([xn, yn, 1.0], dtype=np.float64)


def deproject_pixel_to_cam_mm(
    u: float,
    v: float,
    depth_mm: float,
    intrinsics: CameraIntrinsics,
) -> np.ndarray:
    """Back-project pixel `(u, v)` and aligned Z-depth (mm) to 3D `[X_c, Y_c, Z_c]` (mm)."""
    if not math.isfinite(depth_mm) or depth_mm <= 0.0:
        raise ValueError(f"depth_mm must be finite and > 0, got {depth_mm}")
    ray = pixel_to_normalized_ray(u, v, intrinsics)
    return ray * float(depth_mm)


def project_cam_mm_to_pixel(pt_cam_mm: np.ndarray, intrinsics: CameraIntrinsics) -> np.ndarray:
    """Project 3D camera point `(X_c, Y_c, Z_c)` (mm) back to pixel `(u, v)`."""
    p = np.asarray(pt_cam_mm, dtype=np.float64).reshape(1, 1, 3)
    if p[0, 0, 2] <= 1e-6:
        raise ValueError("Cannot project point with Z_c <= 0.")
    rvec = np.zeros((3, 1), dtype=np.float64)
    tvec = np.zeros((3, 1), dtype=np.float64)
    img_pts, _ = cv2.projectPoints(p, rvec, tvec, intrinsics.camera_matrix(), intrinsics.dist_coeffs())
    return img_pts.reshape(2).astype(np.float64)


def validate_so3_rotation(R: np.ndarray, tol: float = 1e-6) -> dict[str, float]:
    """Assert `R` is a proper right-handed 3x3 rotation matrix in SO(3)."""
    R_arr = np.asarray(R, dtype=np.float64)
    if R_arr.shape != (3, 3):
        raise ValueError(f"Rotation matrix must be shape (3, 3), got {R_arr.shape}.")
    if not np.all(np.isfinite(R_arr)):
        raise ValueError("Rotation matrix contains non-finite values.")
    ortho_err = float(np.linalg.norm(R_arr @ R_arr.T - np.eye(3), ord="fro"))
    det = float(np.linalg.det(R_arr))
    if ortho_err > tol:
        raise ValueError(f"Rotation matrix fails orthogonality check: ||R*R^T - I||_F = {ortho_err:.3e}")
    if det <= 0.0 or abs(det - 1.0) > tol:
        raise ValueError(f"Rotation matrix fails right-handed SO(3) determinant check: det(R) = {det:.9f}")
    return {"det": det, "ortho_err": ortho_err}


def validate_se3_transform(T: np.ndarray, tol: float = 1e-6) -> dict[str, float]:
    """Assert `T` is a valid 4x4 homogeneous rigid transform in SE(3)."""
    T_arr = np.asarray(T, dtype=np.float64)
    if T_arr.shape != (4, 4):
        raise ValueError(f"Transform matrix must be shape (4, 4), got {T_arr.shape}.")
    if not np.all(np.isfinite(T_arr)):
        raise ValueError("Transform matrix contains non-finite values.")
    bottom_err = float(np.linalg.norm(T_arr[3, :] - np.array([0.0, 0.0, 0.0, 1.0])))
    if bottom_err > tol:
        raise ValueError(f"SE(3) bottom row invalid: {T_arr[3, :].tolist()}")
    so3_diag = validate_so3_rotation(T_arr[:3, :3], tol=tol)
    so3_diag["bottom_err"] = bottom_err
    return so3_diag


def make_se3(R: np.ndarray, t_mm: np.ndarray) -> np.ndarray:
    """Build and validate a 4x4 homogeneous transform from `R` and `t_mm`."""
    validate_so3_rotation(R)
    t = np.asarray(t_mm, dtype=np.float64).reshape(3)
    if not np.all(np.isfinite(t)):
        raise ValueError("Translation vector contains non-finite values.")
    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = R
    T[:3, 3] = t
    return T


def invert_se3(T: np.ndarray) -> np.ndarray:
    """Invert a 4x4 SE(3) matrix cleanly."""
    validate_se3_transform(T)
    R = T[:3, :3]
    t = T[:3, 3]
    T_inv = np.eye(4, dtype=np.float64)
    T_inv[:3, :3] = R.T
    T_inv[:3, 3] = -(R.T @ t)
    return T_inv


def transform_points(T: np.ndarray, pts_nx3: np.ndarray) -> np.ndarray:
    """Apply `p_out = R @ p_in + t` to `(N, 3)` or `(3,)` points."""
    T_arr = np.asarray(T, dtype=np.float64)
    pts = np.asarray(pts_nx3, dtype=np.float64)
    single = pts.ndim == 1
    pts_2d = pts.reshape(-1, 3)
    if pts_2d.shape[0] == 0:
        return np.empty((0, 3), dtype=np.float64)
    out = (T_arr[:3, :3] @ pts_2d.T).T + T_arr[:3, 3]
    return out[0] if single else out


def intersect_ray_with_ground_plane(
    u: float,
    v: float,
    intrinsics: CameraIntrinsics,
    T_C2V: np.ndarray,
    min_neg_dz: float = 1e-4,
    plane_z_mm: float = 0.0,
) -> dict[str, Any]:
    """Intersect camera pixel ray `(u, v)` with horizontal vehicle plane `Z_V = plane_z_mm`.

    Camera origin in {V} is `o_V = t_C2V` (with `o_V[2] > plane_z_mm`).
    Normalized ray direction in {V} is `d_V = R_C2V @ d_C`.
    Ray-plane solution: `Z_V(lambda) = o_V[2] + lambda * d_V[2] = plane_z_mm`.
    """
    validate_se3_transform(T_C2V)
    z_plane = float(plane_z_mm)
    ray_c = pixel_to_normalized_ray(u, v, intrinsics)
    ray_c = ray_c / np.linalg.norm(ray_c)
    R_C2V = T_C2V[:3, :3]
    o_V = T_C2V[:3, 3]
    d_V = R_C2V @ ray_c

    if o_V[2] <= z_plane:
        return {
            "valid": False,
            "pt_v_mm": None,
            "lambda_mm": None,
            "ray_dir_v": d_V,
            "reason": f"camera_below_target_plane(o_V_z={o_V[2]:.2f} <= {z_plane:.2f})",
        }
    if d_V[2] >= -float(min_neg_dz):
        return {
            "valid": False,
            "pt_v_mm": None,
            "lambda_mm": None,
            "ray_dir_v": d_V,
            "reason": f"ray_not_pointing_downward(d_V_z={d_V[2]:.5f})",
        }
    lam = float((z_plane - float(o_V[2])) / float(d_V[2]))
    if not math.isfinite(lam) or lam <= 0.0:
        return {
            "valid": False,
            "pt_v_mm": None,
            "lambda_mm": None,
            "ray_dir_v": d_V,
            "reason": "non_positive_ray_range",
        }
    pt_v = o_V + lam * d_V
    pt_v[2] = z_plane
    return {
        "valid": True,
        "pt_v_mm": pt_v,
        "lambda_mm": lam,
        "ray_dir_v": d_V,
        "reason": "ok",
    }


def compute_camera_mount_euler_deg(R_C2V: np.ndarray) -> dict[str, float]:
    """Compute intuitive oblique mounting angles of camera `{C}` in `{V}`.

    - ``pitch_down_deg``: positive when optical axis `+Z_C` points downward (`Z_V < 0`).
    - ``yaw_deg``: horizontal azimuth of `+Z_C` in `{V}` (0 deg = straight ahead `+X_V`, +90 = left).
    - ``roll_deg``: camera image `+X_C` roll relative to horizontal right direction.
    """
    validate_so3_rotation(R_C2V)
    x_c_in_v = R_C2V[:, 0]
    z_c_in_v = R_C2V[:, 2]

    horiz = math.hypot(z_c_in_v[0], z_c_in_v[1])
    pitch_down_deg = math.degrees(math.atan2(-z_c_in_v[2], horiz))
    yaw_deg = math.degrees(math.atan2(z_c_in_v[1], z_c_in_v[0]))

    right0 = np.cross(z_c_in_v, np.array([0.0, 0.0, 1.0], dtype=np.float64))
    r_norm = float(np.linalg.norm(right0))
    if r_norm > 1e-6:
        right0 = right0 / r_norm
        down0 = np.cross(z_c_in_v, right0)
        down0 = down0 / max(1e-12, float(np.linalg.norm(down0)))
        roll_deg = math.degrees(math.atan2(float(np.dot(x_c_in_v, down0)), float(np.dot(x_c_in_v, right0))))
    else:
        roll_deg = 0.0

    return {
        "pitch_down_deg": float(pitch_down_deg),
        "yaw_deg": float(yaw_deg),
        "roll_deg": float(roll_deg),
    }


def make_mount_a_rotation_from_euler_deg(
    pitch_down_deg: float,
    yaw_deg: float = 0.0,
    roll_deg: float = 0.0,
) -> np.ndarray:
    """Construct `R_C2V` from intuitive Mount A oblique camera angles (inverse of above)."""
    p = math.radians(pitch_down_deg)
    y = math.radians(yaw_deg)
    r = math.radians(roll_deg)

    # Optical axis +Z_C in {V}
    z_c = np.array(
        [math.cos(p) * math.cos(y), math.cos(p) * math.sin(y), -math.sin(p)],
        dtype=np.float64,
    )
    z_c /= np.linalg.norm(z_c)
    up_v = np.array([0.0, 0.0, 1.0], dtype=np.float64)
    right0 = np.cross(z_c, up_v)
    if np.linalg.norm(right0) < 1e-6:
        right0 = np.array([0.0, -1.0, 0.0], dtype=np.float64)
    else:
        right0 /= np.linalg.norm(right0)
    down0 = np.cross(z_c, right0)
    down0 /= np.linalg.norm(down0)

    x_c = math.cos(r) * right0 + math.sin(r) * down0
    x_c /= np.linalg.norm(x_c)
    y_c = np.cross(z_c, x_c)
    y_c /= np.linalg.norm(y_c)

    # Columns of R_C2V are {C} basis vectors expressed in {V}
    R_C2V = np.column_stack([x_c, y_c, z_c])
    validate_so3_rotation(R_C2V)
    return R_C2V

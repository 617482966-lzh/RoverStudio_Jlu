# -*- coding: utf-8 -*-
"""Business Module 1: Camera-Vehicle Semi-Automatic Calibration Workflow (Functions 2 & 3).

Implements:
- Function 2: Z-axis ground touch-off (`0.5 mm @ 3.0 mm/s` micro-step jog -> `s_ground_mm`)
  and board-alignment hover (`2.0 mm/s` -> `s_ground_mm - 1.5 mm` for GP290 `C7` placement,
  auto-retract to `0.0 mm` at `2.0 mm/s`).
- Function 3: 3-stop straight-line reverse sampling (`35.0 mm/s`: `-250, -140, -140 mm`,
  `1.0 s` brake settle, optional steel-ruler `d1_mm`), 10-frame RGB-D GP290 `11x8` chessboard
  detection (`cv2.findChessboardCornersSB` canonically ordered left->right, bottom->top) +
  `7x7` median depth (`150~2000 mm`) + `200.0 x 140.0 mm` 3D geometry check, Mount A closed-form
  `T_C2V` calibration (never calls OpenCV's planar AX=XB solver), `board_thickness_mm` compensation,
  `odom_slip_scale`, `max_yaw_drift_deg` (> 1.0 deg warning), and `calib_mount_a.yaml` export.
"""

from __future__ import annotations

from collections import defaultdict
from dataclasses import asdict, dataclass
from datetime import datetime, timezone
import json
import logging
import math
from pathlib import Path
import sys
import time
from typing import Any, Callable

import cv2
import numpy as np
import yaml

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from hand_eye_calibration.adapters import (
    AlignedRGBD,
    CameraAdapter,
    GuardedChassisController,
    GuardedPenController,
    SafetyInterlockGuard,
)
from hand_eye_calibration.geometry_utils import (
    compute_camera_mount_euler_deg,
    deproject_pixel_to_cam_mm,
    make_se3,
    sample_roi_median_depth_mm,
    transform_points,
    validate_se3_transform,
    validate_so3_rotation,
)

logger = logging.getLogger(__name__)


@dataclass
class MountAChessboardCalibConfig:
    """Parameters for GP290 12*9-20 touch-off, reverse sampling, and Mount A solver."""

    board_name: str = "GP290 12*9-20"
    pattern_cols: int = 11
    pattern_rows: int = 8
    square_size_mm: float = 20.0
    ref_corner_row: int = 0
    ref_corner_col: int = 7  # C7 (8th inner corner on bottom row)
    ref_offset_y_mm: float = 0.0  # lateral offset of ref corner from O_V along +Y_V (left +)
    board_thickness_mm: float = 0.0

    # Function 2: Z touch-off & board hover
    jog_step_mm: float = 0.5
    jog_speed_mm_s: float = 3.0
    board_hover_clearance_mm: float = 1.5
    board_hover_speed_mm_s: float = 2.0
    board_retract_speed_mm_s: float = 2.0
    retract_speed_mm_s: float = 35.0

    # Function 3: 3-stop reverse sampling
    reverse_speed_mm_s: float = 35.0
    station_steps_mm: tuple[float, float, float] = (-250.0, -140.0, -140.0)
    settle_s: float = 1.0
    frames_per_station: int = 10
    max_capture_attempts: int = 20
    min_frame_hits: int = 7
    depth_roi_size: int = 7
    min_roi_valid_pixels: int = 10
    depth_min_mm: float = 150.0
    depth_max_mm: float = 2000.0
    max_roi_mad_mm: float = 15.0
    temporal_outlier_mm: float = 15.0

    # Validation & warnings
    expected_row0_mm: float | None = None
    expected_col0_mm: float | None = None
    geom_check_tol_mm: float = 8.0
    yaw_drift_warn_deg: float = 1.0

    def __post_init__(self) -> None:
        if self.expected_row0_mm is None:
            self.expected_row0_mm = float(int(self.pattern_cols) - 1) * float(self.square_size_mm)
        if self.expected_col0_mm is None:
            self.expected_col0_mm = float(int(self.pattern_rows) - 1) * float(self.square_size_mm)

    @property
    def ref_corner_index(self) -> int:
        return int(self.ref_corner_row) * int(self.pattern_cols) + int(self.ref_corner_col)


def detect_and_reorder_chessboard_11x8(
    color_bgr: np.ndarray,
    cols: int = 11,
    rows: int = 8,
) -> tuple[np.ndarray, np.ndarray] | None:
    """Detect `(11, 8)` inner corners via `findChessboardCornersSB` and canonicalize order.

    Canonical ordering enforced unconditionally:
    - `row 0..rows-1`: bottom -> top in image (`mean(v_row0) > mean(v_row_last)`)
    - `col 0..cols-1`: left -> right in image (`mean(u_col0) < mean(u_col_last)`)
    Returns `(grid_rows_x_cols_x_2, flat_Nx2)` or `None` if detection fails.
    """
    gray = cv2.cvtColor(color_bgr, cv2.COLOR_BGR2GRAY) if color_bgr.ndim == 3 else color_bgr
    flags = (
        cv2.CALIB_CB_NORMALIZE_IMAGE
        | cv2.CALIB_CB_EXHAUSTIVE
        | cv2.CALIB_CB_ACCURACY
    )
    ret, corners = cv2.findChessboardCornersSB(gray, (int(cols), int(rows)), flags=flags)
    if not ret or corners is None:
        return None

    pts = np.asarray(corners, dtype=np.float32).reshape(-1, 2)
    if pts.shape[0] != int(cols) * int(rows):
        return None

    grid = pts.reshape(int(rows), int(cols), 2).copy()

    # Check if OpenCV returned transposed or upright vs inverted row/col axes:
    # For horizontal GP290 between tracks, columns run predominantly horizontally (du >> dv).
    row_span_x = abs(float(np.mean(grid[:, -1, 0]) - np.mean(grid[:, 0, 0])))
    col_span_x = abs(float(np.mean(grid[-1, :, 0]) - np.mean(grid[0, :, 0])))
    if col_span_x > row_span_x and int(rows) == int(cols):
        grid = np.transpose(grid, (1, 0, 2)).copy()

    # Enforce bottom -> top for row 0..rows-1 (larger image y is closer to rover = row 0)
    if float(np.mean(grid[0, :, 1])) < float(np.mean(grid[-1, :, 1])):
        grid = grid[::-1, :, :].copy()

    # Enforce left -> right for col 0..cols-1 (smaller image x is left = col 0)
    if float(np.mean(grid[:, 0, 0])) > float(np.mean(grid[:, -1, 0])):
        grid = grid[:, ::-1, :].copy()

    flat = grid.reshape(-1, 2)
    return grid, flat


def sample_chessboard_station_10frames(
    camera: CameraAdapter,
    cfg: MountAChessboardCalibConfig,
    *,
    on_frame: Callable[[AlignedRGBD, np.ndarray | None, int, int], None] | None = None,
    abort_check: Callable[[], bool] | None = None,
) -> dict[str, Any]:
    """Capture 10 aligned RGB-D frames, extract 7x7 ROI median depths, average 3D corners."""
    n_corners = int(cfg.pattern_cols) * int(cfg.pattern_rows)
    per_idx_pts: dict[int, list[np.ndarray]] = defaultdict(list)
    per_idx_uv: dict[int, list[np.ndarray]] = defaultdict(list)

    captured_frames = 0
    attempts = 0
    intrinsics_dict: dict[str, Any] | None = None

    while captured_frames < cfg.frames_per_station and attempts < cfg.max_capture_attempts:
        if abort_check is not None and abort_check():
            raise RuntimeError("Chessboard sampling aborted by emergency stop.")
        attempts += 1
        rgbd: AlignedRGBD = camera.get_aligned_rgbd()
        if intrinsics_dict is None:
            intrinsics_dict = rgbd.to_intrinsics().to_dict()
        det = detect_and_reorder_chessboard_11x8(
            rgbd.color_bgr, cols=cfg.pattern_cols, rows=cfg.pattern_rows
        )
        if det is None:
            if on_frame is not None:
                on_frame(rgbd, None, captured_frames, cfg.frames_per_station)
            continue
        captured_frames += 1
        grid, flat_uv = det
        if on_frame is not None:
            on_frame(rgbd, grid, captured_frames, cfg.frames_per_station)
        intr = rgbd.to_intrinsics()
        for idx in range(n_corners):
            u, v = float(flat_uv[idx, 0]), float(flat_uv[idx, 1])
            med_d, _ = sample_roi_median_depth_mm(
                rgbd.depth_mm,
                u,
                v,
                roi_size=cfg.depth_roi_size,
                min_mm=cfg.depth_min_mm,
                max_mm=cfg.depth_max_mm,
                min_valid_pixels=cfg.min_roi_valid_pixels,
                max_mad_mm=cfg.max_roi_mad_mm,
            )
            if med_d is None:
                continue
            pt_c = deproject_pixel_to_cam_mm(u, v, med_d, intr)
            per_idx_pts[idx].append(pt_c)
            per_idx_uv[idx].append(np.array([u, v], dtype=np.float32))

    if captured_frames < cfg.min_frame_hits:
        raise RuntimeError(
            f"Only {captured_frames}/{cfg.frames_per_station} frames detected GP290 {cfg.pattern_cols}x{cfg.pattern_rows} chessboard."
        )

    valid_indices: list[int] = []
    pts_mean_list: list[np.ndarray] = []
    pts_std_list: list[np.ndarray] = []
    uv_mean_list: list[np.ndarray] = []
    idx_to_pt: dict[int, np.ndarray] = {}

    for idx in range(n_corners):
        samples = per_idx_pts.get(idx)
        if not samples or len(samples) < cfg.min_frame_hits:
            continue
        stack = np.vstack(samples)
        med = np.median(stack, axis=0)
        dists = np.linalg.norm(stack - med, axis=1)
        inliers = stack[dists <= cfg.temporal_outlier_mm]
        if inliers.shape[0] < cfg.min_frame_hits:
            continue
        uv_stack = np.vstack(per_idx_uv[idx])[dists <= cfg.temporal_outlier_mm]
        pt_mean = np.mean(inliers, axis=0)
        valid_indices.append(idx)
        pts_mean_list.append(pt_mean)
        pts_std_list.append(np.std(inliers, axis=0))
        uv_mean_list.append(np.mean(uv_stack, axis=0))
        idx_to_pt[idx] = pt_mean

    if not valid_indices:
        raise RuntimeError("No chessboard corners survived 10-frame 7x7 depth filtering.")

    # Verify 3D ground truth size of first row (200.0 mm) and first column (140.0 mm)
    idx_r0_c0 = 0
    idx_r0_c_end = cfg.pattern_cols - 1
    idx_r_end_c0 = (cfg.pattern_rows - 1) * cfg.pattern_cols
    row0_dist = (
        float(np.linalg.norm(idx_to_pt[idx_r0_c_end] - idx_to_pt[idx_r0_c0]))
        if (idx_r0_c0 in idx_to_pt and idx_r0_c_end in idx_to_pt)
        else None
    )
    col0_dist = (
        float(np.linalg.norm(idx_to_pt[idx_r_end_c0] - idx_to_pt[idx_r0_c0]))
        if (idx_r0_c0 in idx_to_pt and idx_r_end_c0 in idx_to_pt)
        else None
    )
    row0_err = abs(row0_dist - cfg.expected_row0_mm) if row0_dist is not None else None
    col0_err = abs(col0_dist - cfg.expected_col0_mm) if col0_dist is not None else None
    geom_valid = (
        row0_err is not None
        and col0_err is not None
        and row0_err <= cfg.geom_check_tol_mm
        and col0_err <= cfg.geom_check_tol_mm
    )

    return {
        "corner_indices": np.asarray(valid_indices, dtype=np.int32),
        "pts_cam_mm": np.vstack(pts_mean_list).astype(np.float64),
        "pts_cam_std_mm": np.vstack(pts_std_list).astype(np.float64),
        "uv_px": np.vstack(uv_mean_list).astype(np.float32),
        "frames_captured": int(captured_frames),
        "attempts": int(attempts),
        "row0_3d_dist_mm": row0_dist,
        "col0_3d_dist_mm": col0_dist,
        "row0_err_mm": row0_err,
        "col0_err_mm": col0_err,
        "geometry_valid": bool(geom_valid),
        "camera_intrinsics": intrinsics_dict,
    }


def _fit_station_yaw_deg(
    station: dict[str, Any],
    R_C2V: np.ndarray,
    cols: int,
    rows: int,
) -> float | None:
    """Estimate chessboard horizontal edge orientation (deg) in {V} XY plane at one station."""
    idx_to_v: dict[int, np.ndarray] = {}
    pts_v = (R_C2V @ station["pts_cam_mm"].T).T
    for idx, pv in zip(station["corner_indices"].tolist(), pts_v):
        idx_to_v[int(idx)] = pv

    vecs_xy: list[np.ndarray] = []
    for r in range(rows):
        row_ids = [r * cols + c for c in range(cols) if (r * cols + c) in idx_to_v]
        if len(row_ids) >= 2:
            v = idx_to_v[row_ids[-1]][:2] - idx_to_v[row_ids[0]][:2]
            norm = float(np.linalg.norm(v))
            if norm > 20.0:
                vecs_xy.append(v / norm)
    if not vecs_xy:
        return None
    mean_v = np.mean(np.vstack(vecs_xy), axis=0)
    return float(np.degrees(np.arctan2(mean_v[1], mean_v[0])))


def solve_mount_a_chessboard_extrinsics(
    stations: list[dict[str, Any]],
    cfg: MountAChessboardCalibConfig,
    *,
    s_ground_mm: float | None = None,
) -> dict[str, Any]:
    """Closed-form Mount A calibration from multi-stop GP290 chessboard samples (planar-safe).

    Supports two distance modes:
    1. ``measured_per_station``: every station supplies ``measured_reverse_mm`` (post-measured
       true longitudinal distance relative to the reference origin, increasing as chassis
       moves backward away from the board) plus optional ``measured_lateral_mm`` (lateral
       displacement along ``+Y_V``, rover left positive). Stations may be captured in any
       forward/backward sequence and are sorted by ``(measured_reverse_mm, measured_lateral_mm)``;
       wheel odometry errors do not affect ``T_C2V``.
    2. ``d1_plus_odom``: legacy auto-reverse mode using ``d1_ruler_mm`` at station 1 plus
       wheel odometry deltas with optical slip-scale regression.
    """
    if len(stations) < 2:
        raise ValueError("Need at least 2 reverse stations to solve Mount A extrinsics.")

    ref_y0_mm = float(cfg.ref_offset_y_mm)
    has_any_measured = any(st.get("measured_reverse_mm") is not None for st in stations)
    if has_any_measured:
        missing = [
            int(st.get("station_idx", idx + 1))
            for idx, st in enumerate(stations)
            if st.get("measured_reverse_mm") is None
        ]
        if missing:
            raise ValueError(
                f"Missing measured_reverse_mm for station(s): {missing}. "
                "Fill in measured reverse distances for all stations before solving."
            )
        distance_source_mode = "measured_per_station"
        stations_sorted = sorted(
            stations,
            key=lambda s: (
                float(s["measured_reverse_mm"]),
                float(s.get("measured_lateral_mm") or 0.0),
            ),
        )
        pts_2d = np.array(
            [
                [
                    float(st["measured_reverse_mm"]),
                    ref_y0_mm + float(st.get("measured_lateral_mm") or 0.0),
                ]
                for st in stations_sorted
            ],
            dtype=np.float64,
        )
        span_2d = max(
            float(np.linalg.norm(pts_2d[i] - pts_2d[j]))
            for i in range(len(pts_2d))
            for j in range(i + 1, len(pts_2d))
        )
        if span_2d < 10.0:
            raise ValueError(
                "Station measured planar displacement span is < 10.0 mm; "
                "move chassis between stations before capturing."
            )
    else:
        distance_source_mode = "d1_plus_odom"
        stations_sorted = sorted(stations, key=lambda s: float(s["reverse_odom_mm"]))

    all_pts = np.vstack([s["pts_cam_mm"] for s in stations_sorted])
    if all_pts.shape[0] < 6:
        raise ValueError("Too few 3D chessboard points across stations.")

    # 1. SVD Ground Plane Normal Fitting -> +Z_V (upward)
    centroid_c = np.mean(all_pts, axis=0)
    _, svals, vh = np.linalg.svd(all_pts - centroid_c, full_matrices=False)
    if svals[1] <= 1e-6 or svals[1] < 10.0 * svals[2]:
        raise ValueError(f"Degenerate ground plane SVD: singular_values={svals.tolist()}")
    z_c = vh[2, :].astype(np.float64)
    z_c /= np.linalg.norm(z_c)
    if float(np.dot(z_c, centroid_c)) > 0.0:
        z_c = -z_c
    plane_rms_mm = float(np.sqrt(np.mean(((all_pts - centroid_c) @ z_c) ** 2)))

    # 2. Trajectory Projection / 2D Planar SO(2) Procrustes -> +X_V
    tracks: dict[int, list[tuple[float, float, np.ndarray]]] = defaultdict(list)
    odom_tracks: dict[int, list[tuple[float, np.ndarray]]] = defaultdict(list)
    y_vals_all: list[float] = []
    for st in stations_sorted:
        if has_any_measured:
            track_x = float(st["measured_reverse_mm"])
            track_y = ref_y0_mm + float(st.get("measured_lateral_mm") or 0.0)
        else:
            track_x = float(st["reverse_odom_mm"])
            track_y = ref_y0_mm
        y_vals_all.append(track_y)
        r_odom = float(st.get("reverse_odom_mm", 0.0))
        for cid, pt in zip(st["corner_indices"].tolist(), st["pts_cam_mm"]):
            pt_arr = np.asarray(pt, dtype=np.float64)
            tracks[int(cid)].append((track_x, track_y, pt_arr))
            odom_tracks[int(cid)].append((r_odom, pt_arr))

    has_lateral_motion = has_any_measured and (max(y_vals_all) - min(y_vals_all) >= 1.0)
    common_count = 0
    if has_lateral_motion:
        ref_axis = np.array([1.0, 0.0, 0.0], dtype=np.float64)
        if abs(float(np.dot(ref_axis, z_c))) > 0.9:
            ref_axis = np.array([0.0, 1.0, 0.0], dtype=np.float64)
        e1 = np.cross(ref_axis, z_c)
        e1 /= np.linalg.norm(e1)
        e2 = np.cross(z_c, e1)
        e2 /= np.linalg.norm(e2)

        cov_2d = np.zeros((2, 2), dtype=np.float64)
        for cid, obs in sorted(tracks.items()):
            if len(obs) < 2:
                continue
            obs_s = sorted(obs, key=lambda x: (x[0], x[1]))
            v_mat = np.array([[o[0], o[1]] for o in obs_s], dtype=np.float64)
            dv = v_mat - np.mean(v_mat, axis=0)
            if float(np.sum(dv ** 2)) < 1.0:
                continue
            common_count += 1
            pts_c = np.vstack([o[2] for o in obs_s])
            u_mat = np.column_stack([pts_c @ e1, pts_c @ e2])
            du = u_mat - np.mean(u_mat, axis=0)
            cov_2d += dv.T @ du

        if common_count == 0 or float(np.linalg.norm(cov_2d)) <= 1e-6:
            raise ValueError("No common chessboard corners across stations.")
        u_s, _, vt_s = np.linalg.svd(cov_2d)
        det_sign = 1.0 if float(np.linalg.det(u_s @ vt_s)) >= 0.0 else -1.0
        r_2d = u_s @ np.diag([1.0, det_sign]) @ vt_s
        x_c = r_2d[0, 0] * e1 + r_2d[0, 1] * e2
        x_c = x_c - float(np.dot(x_c, z_c)) * z_c
        x_c /= np.linalg.norm(x_c)
    else:
        num_vec = np.zeros(3, dtype=np.float64)
        denom = 0.0
        for cid, obs in sorted(tracks.items()):
            if len(obs) < 2:
                continue
            obs_s = sorted(obs, key=lambda x: (x[0], x[1]))
            d_vals = np.array([o[0] for o in obs_s], dtype=np.float64)
            if np.max(d_vals) - np.min(d_vals) < 1.0:
                continue
            common_count += 1
            pts_c = np.vstack([o[2] for o in obs_s])
            pts_plane = pts_c - np.outer(pts_c @ z_c, z_c)
            dd = d_vals - np.mean(d_vals)
            dp = pts_plane - np.mean(pts_plane, axis=0)
            num_vec += np.sum(dd[:, None] * dp, axis=0)
            denom += float(np.sum(dd ** 2))

        if denom <= 1e-6 or common_count == 0:
            raise ValueError("No common chessboard corners across reverse stations.")
        x_c = num_vec / denom
        x_c = x_c - float(np.dot(x_c, z_c)) * z_c
        x_c /= np.linalg.norm(x_c)

    # 3. Right-Handed SO(3) construction (+Y_V = +Z_V x +X_V) & determinant check
    y_c = np.cross(z_c, x_c)
    y_c /= np.linalg.norm(y_c)
    R_C2V = np.vstack([x_c, y_c, z_c]).astype(np.float64)
    so3_diag = validate_so3_rotation(R_C2V, tol=1e-9)

    if float(R_C2V[0, 2]) <= 0.0:
        raise ValueError(
            "Inverted station distance sign detected (camera optical +Z points along -X_V). "
            "Ensure measured_reverse_mm increases as the chassis moves backward away from the board."
        )

    # 4. Optical vs measured / wheel odometry scale diagnostics
    dv_num = 0.0
    dv_den = 0.0
    pair_count = 0
    for cid, obs in sorted(tracks.items()):
        if len(obs) < 2:
            continue
        obs_s = sorted(obs, key=lambda x: (x[0], x[1]))
        for i in range(len(obs_s) - 1):
            dx_m = obs_s[i + 1][0] - obs_s[i][0]
            dy_m = obs_s[i + 1][1] - obs_s[i][1]
            norm2 = dx_m * dx_m + dy_m * dy_m
            if norm2 <= 1.0:
                continue
            dp_c = obs_s[i + 1][2] - obs_s[i][2]
            ds_x = float(np.dot(dp_c, x_c))
            ds_y = float(np.dot(dp_c, y_c))
            dv_num += dx_m * ds_x + dy_m * ds_y
            dv_den += norm2
            pair_count += 1

    if pair_count == 0 or dv_den <= 1e-6:
        raise ValueError("Insufficient incremental reverse pairs for trajectory regression.")
    primary_scale = float(dv_num / dv_den)
    if primary_scale <= 0.0:
        raise ValueError(f"Invalid negative/zero trajectory scale: {primary_scale:.6f}")

    odom_polarity_inverted = False
    if has_any_measured:
        optical_scale_vs_measured = primary_scale
        scale_consistency_warning = bool(abs(optical_scale_vs_measured - 1.0) > 0.15)
        capture_ordered = sorted(stations_sorted, key=lambda s: int(s.get("station_idx", 0)))
        pair_dr: list[float] = []
        pair_ds: list[float] = []
        for idx_s in range(len(capture_ordered) - 1):
            st_a = capture_ordered[idx_s]
            st_b = capture_ordered[idx_s + 1]
            dr_o = float(st_b.get("reverse_odom_mm", 0.0)) - float(st_a.get("reverse_odom_mm", 0.0))
            if abs(dr_o) < 1.0:
                continue
            map_a = {
                int(cid): np.asarray(pt, dtype=np.float64)
                for cid, pt in zip(st_a["corner_indices"].tolist(), st_a["pts_cam_mm"])
            }
            map_b = {
                int(cid): np.asarray(pt, dtype=np.float64)
                for cid, pt in zip(st_b["corner_indices"].tolist(), st_b["pts_cam_mm"])
            }
            common_ids = sorted(set(map_a).intersection(map_b))
            if not common_ids:
                continue
            ds_list = [float(np.dot(map_b[cid] - map_a[cid], x_c)) for cid in common_ids]
            pair_dr.append(dr_o)
            pair_ds.append(float(np.mean(ds_list)))

        if pair_dr:
            o_arr = np.asarray(pair_dr, dtype=np.float64)
            os_arr = np.asarray(pair_ds, dtype=np.float64)
            o_norm = float(np.linalg.norm(o_arr))
            os_norm = float(np.linalg.norm(os_arr))
            o_denom = float(np.dot(o_arr, o_arr))
            o_num = float(np.dot(o_arr, os_arr))
            if o_norm > 5.0 and os_norm > 5.0 and o_denom > 25.0:
                corr = o_num / (o_norm * os_norm)
                signed_scale = o_num / o_denom
                if abs(corr) >= 0.90 and 0.5 <= abs(signed_scale) <= 2.0:
                    if signed_scale > 0.0:
                        odom_slip_scale = float(signed_scale)
                        odom_slip_scale_source = "odom_vs_optical_regression"
                        odom_polarity_inverted = False
                    else:
                        odom_slip_scale = float(abs(signed_scale))
                        odom_slip_scale_source = "odom_vs_optical_inverted_sign"
                        odom_polarity_inverted = True
                else:
                    odom_slip_scale = 1.0
                    odom_slip_scale_source = "default_manual_odom_inconsistent"
            else:
                odom_slip_scale = 1.0
                odom_slip_scale_source = "default_manual_odom_inconsistent"
        else:
            odom_slip_scale = 1.0
            odom_slip_scale_source = "default_manual_no_odom"
    else:
        odom_slip_scale = primary_scale
        odom_slip_scale_source = "odom_vs_optical_regression"
        optical_scale_vs_measured = 1.0
        scale_consistency_warning = False

    # 5. Cross-station horizontal edge yaw drift check (> 1.0 deg warning)
    yaws_deg = [
        _fit_station_yaw_deg(st, R_C2V, cfg.pattern_cols, cfg.pattern_rows)
        for st in stations_sorted
    ]
    valid_yaws = [y for y in yaws_deg if y is not None]
    if len(valid_yaws) >= 2:
        unwrapped = np.degrees(np.unwrap(np.radians(valid_yaws)))
        max_yaw_drift_deg = float(np.max(unwrapped) - np.min(unwrapped))
    else:
        max_yaw_drift_deg = 0.0
    yaw_drift_warning = bool(max_yaw_drift_deg > cfg.yaw_drift_warn_deg)

    # 6. Translation t_C2V anchored at ref corner, measured/odom d_k, y_k, and board_thickness_mm
    ref_idx = cfg.ref_corner_index
    st0 = stations_sorted[0]
    odom_1 = float(st0.get("reverse_odom_mm", 0.0))
    d1_ruler = st0.get("d1_ruler_mm")
    if has_any_measured:
        d1_effective_mm = float(st0["measured_reverse_mm"])
    else:
        d1_effective_mm = (
            float(d1_ruler) if d1_ruler is not None else float(odom_slip_scale * odom_1)
        )

    def _station_effective_x(st: dict[str, Any]) -> float:
        if has_any_measured:
            return float(st["measured_reverse_mm"])
        return d1_effective_mm + odom_slip_scale * (float(st["reverse_odom_mm"]) - odom_1)

    def _station_effective_y(st: dict[str, Any]) -> float:
        if has_any_measured:
            return ref_y0_mm + float(st.get("measured_lateral_mm") or 0.0)
        return ref_y0_mm

    tx_vals: list[float] = []
    ty_vals: list[float] = []
    for st in stations_sorted:
        ids = st["corner_indices"].tolist()
        if ref_idx not in ids:
            continue
        k_idx = ids.index(ref_idx)
        p_c_ref = np.asarray(st["pts_cam_mm"][k_idx], dtype=np.float64)
        q_v = R_C2V @ p_c_ref
        d_k = _station_effective_x(st)
        y_k = _station_effective_y(st)
        tx_vals.append(d_k - float(q_v[0]))
        ty_vals.append(y_k - float(q_v[1]))

    if not tx_vals:
        raise ValueError(
            f"Reference corner (row={cfg.ref_corner_row}, col={cfg.ref_corner_col}) "
            "was not detected at any station."
        )

    t_x = float(np.mean(tx_vals))
    t_y = float(np.mean(ty_vals))
    # Board top surface sits at Z_V = +board_thickness_mm above real ground Z_V = 0
    t_z = float(cfg.board_thickness_mm) - float(np.dot(z_c, centroid_c))
    t_C2V = np.array([t_x, t_y, t_z], dtype=np.float64)
    T_C2V = make_se3(R_C2V, t_C2V)
    validate_se3_transform(T_C2V, tol=1e-9)

    # 7. Per-station 3D residuals against GP290 physical grid (Z_V = board_thickness_mm)
    # Build nominal grid at Station 1 assuming circular mean board yaw
    if valid_yaws:
        yr = np.radians(valid_yaws)
        mean_yaw_rad = float(np.arctan2(np.mean(np.sin(yr)), np.mean(np.cos(yr))))
    else:
        mean_yaw_rad = -math.pi / 2.0
    # Note: along row (col increases), nominal vector in {V} is (0, -20) -> yaw = -90 deg
    # Rotate ideal grid around ref corner by delta_yaw = mean_yaw_rad - (-pi/2)
    delta_yaw = mean_yaw_rad - (-math.pi / 2.0)
    cd, sd = math.cos(delta_yaw), math.sin(delta_yaw)
    per_station_summary: list[dict[str, Any]] = []
    max_outlier = {"station_idx": -1, "row": -1, "col": -1, "err_3d_mm": -1.0}
    all_errs: list[float] = []

    for st in stations_sorted:
        d_k = _station_effective_x(st)
        y_k = _station_effective_y(st)
        pts_v = transform_points(T_C2V, st["pts_cam_mm"])
        st_errs: list[float] = []
        for idx, pv in zip(st["corner_indices"].tolist(), pts_v):
            r = int(idx) // cfg.pattern_cols
            c = int(idx) % cfg.pattern_cols
            # Local planar offsets from ref corner (dx along row -> +X_V, dy along col -> -Y_V)
            lx = float(r - cfg.ref_corner_row) * cfg.square_size_mm
            ly = -float(c - cfg.ref_corner_col) * cfg.square_size_mm
            rx = cd * lx - sd * ly
            ry = sd * lx + cd * ly
            pred_v = np.array(
                [rx + d_k, ry + y_k, float(cfg.board_thickness_mm)], dtype=np.float64
            )
            e3 = float(np.linalg.norm(pv - pred_v))
            st_errs.append(e3)
            all_errs.append(e3)
            if e3 > max_outlier["err_3d_mm"]:
                max_outlier = {
                    "station_idx": int(st["station_idx"]),
                    "row": r,
                    "col": c,
                    "err_3d_mm": e3,
                }
        per_station_summary.append(
            {
                "station_idx": int(st["station_idx"]),
                "reverse_odom_mm": float(st.get("reverse_odom_mm", 0.0)),
                "measured_reverse_mm": (
                    float(st["measured_reverse_mm"])
                    if st.get("measured_reverse_mm") is not None
                    else None
                ),
                "measured_lateral_mm": float(st.get("measured_lateral_mm") or 0.0),
                "effective_x_mm": float(d_k),
                "effective_y_mm": float(y_k),
                "valid_corners": int(len(st_errs)),
                "rms_3d_mm": float(np.sqrt(np.mean(np.square(st_errs)))),
                "max_3d_mm": float(np.max(st_errs)),
                "row0_3d_dist_mm": st.get("row0_3d_dist_mm"),
                "col0_3d_dist_mm": st.get("col0_3d_dist_mm"),
                "geometry_valid": st.get("geometry_valid"),
            }
        )

    return {
        "schema_version": "calib_mount_a_yaml_v1",
        "distance_source_mode": distance_source_mode,
        "board_name": cfg.board_name,
        "pattern_size": [int(cfg.pattern_cols), int(cfg.pattern_rows)],
        "square_size_mm": float(cfg.square_size_mm),
        "ref_corner": {"row": int(cfg.ref_corner_row), "col": int(cfg.ref_corner_col)},
        "ref_offset_y_mm": ref_y0_mm,
        "board_thickness_mm": float(cfg.board_thickness_mm),
        "s_ground_mm": float(s_ground_mm) if s_ground_mm is not None else None,
        "T_C2V": [[float(x) for x in row] for row in T_C2V.tolist()],
        "R_C2V": [[float(x) for x in row] for row in R_C2V.tolist()],
        "t_C2V_mm": [float(x) for x in t_C2V.tolist()],
        "odom_slip_scale": float(odom_slip_scale),
        "odom_slip_scale_source": odom_slip_scale_source,
        "odom_polarity_inverted": bool(odom_polarity_inverted),
        "optical_scale_vs_measured": float(optical_scale_vs_measured),
        "scale_consistency_warning": bool(scale_consistency_warning),
        "d1_ruler_mm": float(d1_ruler) if d1_ruler is not None else None,
        "d1_effective_mm": float(d1_effective_mm),
        "so3_check": {k: float(v) for k, v in so3_diag.items()},
        "mount_euler_deg": compute_camera_mount_euler_deg(R_C2V),
        "plane_rms_mm": float(plane_rms_mm),
        "max_yaw_drift_deg": float(max_yaw_drift_deg),
        "yaw_drift_warning": bool(yaw_drift_warning),
        "residual_rms_3d_mm": float(np.sqrt(np.mean(np.square(all_errs)))),
        "residual_max_3d_mm": float(np.max(all_errs)),
        "max_outlier": max_outlier,
        "per_station_summary": per_station_summary,
        "timestamp_iso": datetime.now(timezone.utc).isoformat(),
    }


def _to_json_safe(obj: Any) -> Any:
    """Recursively convert numpy arrays and scalars to JSON-serializable built-ins."""
    if isinstance(obj, np.ndarray):
        return obj.tolist()
    if isinstance(obj, np.bool_):
        return bool(obj)
    if isinstance(obj, np.integer):
        return int(obj)
    if isinstance(obj, np.floating):
        val = float(obj)
        return val if math.isfinite(val) else None
    if isinstance(obj, dict):
        return {str(k): _to_json_safe(v) for k, v in obj.items()}
    if isinstance(obj, (list, tuple)):
        return [_to_json_safe(v) for v in obj]
    return obj


def save_raw_stations_json(
    stations: list[dict[str, Any]],
    path: str | Path,
    *,
    cfg: MountAChessboardCalibConfig | None = None,
    s_ground_mm: float | None = None,
) -> Path:
    """Save raw sampled chessboard stations (plus optional measured distances) to JSON.

    Allows capturing multi-stop 3D corner clouds in the field, measuring exact rover-to-board
    distances afterward with a tape/steel ruler, and solving offline later.
    """
    out_path = Path(path)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    payload: dict[str, Any] = {
        "schema_version": "gp290_raw_stations_v1",
        "saved_at_iso": datetime.now(timezone.utc).isoformat(),
        "s_ground_mm": float(s_ground_mm) if s_ground_mm is not None else None,
        "cfg": _to_json_safe(asdict(cfg)) if cfg is not None else None,
        "stations": [_to_json_safe(st) for st in stations],
    }
    out_path.write_text(
        json.dumps(payload, ensure_ascii=False, indent=2),
        encoding="utf-8",
    )
    return out_path


def load_raw_stations_json(path: str | Path) -> dict[str, Any]:
    """Load raw sampled chessboard stations JSON (`gp290_raw_stations_v1`).

    Restores ``corner_indices`` (int32), ``pts_cam_mm`` (float64), ``pts_cam_std_mm`` (float64),
    and ``uv_px`` (float32) numpy arrays for immediate solving or further GUI editing.
    """
    raw = json.loads(Path(path).read_text(encoding="utf-8"))
    if not isinstance(raw, dict) or raw.get("schema_version") != "gp290_raw_stations_v1":
        raise ValueError(f"Unsupported raw stations JSON schema in {path}")
    stations_in = raw.get("stations")
    if not isinstance(stations_in, list):
        raise ValueError(f"Missing stations list in {path}")

    restored: list[dict[str, Any]] = []
    for idx, st in enumerate(stations_in, start=1):
        if not isinstance(st, dict):
            raise ValueError(f"Station entry #{idx} is not a dict")
        item = dict(st)
        item["station_idx"] = int(item.get("station_idx", idx))
        item["reverse_odom_mm"] = float(item.get("reverse_odom_mm", 0.0))
        if item.get("measured_reverse_mm") is not None:
            item["measured_reverse_mm"] = float(item["measured_reverse_mm"])
        else:
            item["measured_reverse_mm"] = None
        if item.get("step_delta_mm") is not None:
            item["step_delta_mm"] = float(item["step_delta_mm"])
        else:
            item["step_delta_mm"] = None
        if item.get("measured_lateral_mm") is not None:
            item["measured_lateral_mm"] = float(item["measured_lateral_mm"])
        else:
            item["measured_lateral_mm"] = 0.0
        item["corner_indices"] = np.asarray(item["corner_indices"], dtype=np.int32)
        item["pts_cam_mm"] = np.asarray(item["pts_cam_mm"], dtype=np.float64)
        if item.get("pts_cam_std_mm") is not None:
            item["pts_cam_std_mm"] = np.asarray(item["pts_cam_std_mm"], dtype=np.float64)
        if item.get("uv_px") is not None:
            item["uv_px"] = np.asarray(item["uv_px"], dtype=np.float32)
        restored.append(item)

    return {
        "schema_version": "gp290_raw_stations_v1",
        "saved_at_iso": raw.get("saved_at_iso"),
        "s_ground_mm": float(raw["s_ground_mm"]) if raw.get("s_ground_mm") is not None else None,
        "cfg": raw.get("cfg"),
        "stations": restored,
    }


def save_calib_yaml(result: dict[str, Any], path: str | Path = "calib_mount_a.yaml") -> Path:
    """Save Mount A calibration parameters to YAML."""
    out_path = Path(path)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(
        yaml.safe_dump(result, allow_unicode=True, sort_keys=False),
        encoding="utf-8",
    )
    return out_path


def load_calib_yaml(path: str | Path) -> dict[str, Any]:
    """Load and validate `calib_mount_a.yaml`."""
    data = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
    T = np.asarray(data["T_C2V"], dtype=np.float64)
    validate_se3_transform(T, tol=1e-6)
    return data


class SemiAutoCalibrationWorkflow:
    """Orchestrates Function 2 (Z touch-off & board hover) + Function 3 (3-stop Mount A calib)."""

    def __init__(
        self,
        *,
        chassis: GuardedChassisController,
        pen: GuardedPenController,
        camera: CameraAdapter,
        guard: SafetyInterlockGuard,
        cfg: MountAChessboardCalibConfig | None = None,
        step_hook: Callable[[float], None] | None = None,
    ) -> None:
        self.chassis = chassis
        self.pen = pen
        self.camera = camera
        self.guard = guard
        self.cfg = cfg or MountAChessboardCalibConfig()
        self.step_hook = step_hook

    def _wait_s(self, dt_s: float) -> None:
        if dt_s <= 0.0:
            return
        if self.step_hook is not None:
            self.step_hook(dt_s)
        else:
            time.sleep(dt_s)

    def run_z_touch_ground(
        self,
        *,
        input_fn: Callable[[str], str] = input,
    ) -> float:
        """Function 2a: Home to 0.0 mm, interactive 0.5 mm @ 3.0 mm/s jog to feeler-gauge ground."""
        self.chassis.brake_and_lock(settle_s=0.1)
        self.pen.home_to_top(speed_mm_s=self.cfg.retract_speed_mm_s)
        cur_step = float(self.cfg.jog_step_mm)

        while True:
            st = self.pen.read_status()
            cur_z = float(st.position_mm or 0.0)
            cmd = input_fn(
                f"[Z-TOUCH] pos={cur_z:.2f} mm | step={cur_step:.2f} mm @ {self.cfg.jog_speed_mm_s:.1f} mm/s "
                "[ENTER/+=down, -=up, ok=confirm ground, q=abort]: "
            ).strip().lower()
            if cmd in ("", "+", "d", "down"):
                self.pen.jog_step_mm(cur_step, speed_mm_s=self.cfg.jog_speed_mm_s)
            elif cmd in ("-", "u", "up"):
                self.pen.jog_step_mm(-cur_step, speed_mm_s=self.cfg.jog_speed_mm_s)
            elif cmd.startswith("step "):
                cur_step = abs(float(cmd.split(maxsplit=1)[1]))
            elif cmd in ("ok", "y", "yes", "done"):
                final_z = float(self.pen.read_status().position_mm or 0.0)
                if final_z <= 5.0:
                    raise ValueError(f"s_ground_mm={final_z:.2f} mm is implausibly small.")
                return final_z
            elif cmd in ("q", "quit", "abort"):
                self.pen.home_to_top(speed_mm_s=self.cfg.retract_speed_mm_s)
                raise RuntimeError("Z touch-off aborted by operator.")

    def run_board_alignment_hover(
        self,
        s_ground_mm: float,
        *,
        confirm_fn: Callable[[str], str] = input,
    ) -> dict[str, Any]:
        """Function 2b: Lower to `s_ground_mm - 1.5 mm` @ 2.0 mm/s for C7 board taping, then home @ 2.0 mm/s."""
        if self.guard.interlock_enabled:
            self.chassis.brake_and_lock(settle_s=0.1)
        hover_target = float(s_ground_mm) - float(self.cfg.board_hover_clearance_mm)
        if hover_target <= 1.0:
            raise ValueError(f"Invalid hover target {hover_target:.2f} mm from s_ground={s_ground_mm:.2f}")

        hover_pos = self.pen.move_to_position_mm(
            hover_target, speed_mm_s=self.cfg.board_hover_speed_mm_s
        )
        frozen_during_hover = self.guard.vision_frozen
        confirm_fn(
            f"[BOARD ALIGN] Probe hovering at {hover_pos:.2f} mm "
            f"({self.cfg.board_hover_clearance_mm:.1f} mm above ground). "
            f"Align GP290 C7 (row=0, col=7) under tip, tape board flat, then press ENTER to retract..."
        )
        top_status = self.pen.home_to_top(speed_mm_s=self.cfg.board_retract_speed_mm_s)
        return {
            "s_ground_mm": float(s_ground_mm),
            "hover_target_mm": float(hover_target),
            "hover_actual_mm": float(hover_pos),
            "vision_frozen_during_hover": bool(frozen_during_hover),
            "retracted_top_status": asdict(top_status),
        }

    def run_auto_reverse_sampling(
        self,
        *,
        input_fn: Callable[[str], str] = input,
        on_progress: Callable[[dict[str, Any]], None] | None = None,
        on_frame: Callable[[AlignedRGBD, np.ndarray | None, int, int], None] | None = None,
        abort_check: Callable[[], bool] | None = None,
    ) -> list[dict[str, Any]]:
        """Function 3a: 3-stop straight reverse (-250, -140, -140 mm @ 35 mm/s) + 10-frame sampling."""
        self.chassis.brake_and_lock(settle_s=0.1)
        self.chassis.zero_odom()
        ref_imu_yaw_rad: float | None = None
        get_imu_state = getattr(self.chassis, "get_imu_state", None)
        if callable(get_imu_state):
            imu_st0 = get_imu_state()
            if imu_st0 is not None and imu_st0.valid and imu_st0.calibrated:
                ref_imu_yaw_rad = float(imu_st0.yaw_rad)
        stations: list[dict[str, Any]] = []
        cum_reverse_odom = 0.0
        total_stations = len(self.cfg.station_steps_mm)

        for idx, step_mm in enumerate(self.cfg.station_steps_mm, start=1):
            if abort_check is not None and abort_check():
                raise RuntimeError("Calibration aborted by emergency stop.")
            if on_progress is not None:
                on_progress(
                    {
                        "stage": "moving",
                        "station_idx": idx,
                        "total_stations": total_stations,
                        "step_cmd_mm": float(step_mm),
                    }
                )
            move_res = self.chassis.move_linear_distance_mm(
                step_mm,
                speed_mm_s=self.cfg.reverse_speed_mm_s,
                abort_check=abort_check,
                target_yaw_rad=ref_imu_yaw_rad,
            )
            if on_progress is not None:
                on_progress(
                    {
                        "stage": "settling",
                        "station_idx": idx,
                        "total_stations": total_stations,
                    }
                )
            if self.step_hook is not None or self.cfg.settle_s <= 0.15:
                self._wait_s(self.cfg.settle_s)
            else:
                rem = float(self.cfg.settle_s)
                while rem > 0.0:
                    if abort_check is not None and abort_check():
                        raise RuntimeError("Calibration aborted by emergency stop.")
                    dt = min(0.1, rem)
                    self._wait_s(dt)
                    rem -= dt
            odom_st = self.chassis.get_odom_state()
            cum_reverse_odom = -float(odom_st.x_mm)

            d1_ruler_mm: float | None = None
            if idx == 1:
                if on_progress is not None:
                    on_progress(
                        {
                            "stage": "awaiting_ruler",
                            "station_idx": idx,
                            "total_stations": total_stations,
                            "reverse_odom_mm": float(cum_reverse_odom),
                        }
                    )
                raw = input_fn(
                    f"[STATION 1] Chassis reverse_odom={cum_reverse_odom:.2f} mm. "
                    "Enter steel-ruler d1_mm (or press ENTER to use chassis odom): "
                ).strip()
                if abort_check is not None and abort_check():
                    raise RuntimeError("Calibration aborted by emergency stop.")
                if raw:
                    d1_ruler_mm = float(raw)

            if on_progress is not None:
                on_progress(
                    {
                        "stage": "sampling",
                        "station_idx": idx,
                        "total_stations": total_stations,
                        "reverse_odom_mm": float(cum_reverse_odom),
                    }
                )
            sampled = sample_chessboard_station_10frames(
                self.camera, self.cfg, on_frame=on_frame, abort_check=abort_check
            )
            sampled["station_idx"] = idx
            sampled["step_cmd_mm"] = float(step_mm)
            sampled["step_actual_odom_mm"] = float(move_res["actual_odom_mm"])
            sampled["reverse_odom_mm"] = float(cum_reverse_odom)
            sampled["d1_ruler_mm"] = d1_ruler_mm
            sampled["imu_heading_used"] = bool(move_res.get("imu_heading_used", False))
            sampled["imu_max_abs_yaw_err_deg"] = move_res.get("imu_max_abs_yaw_err_deg")
            stations.append(sampled)
            if on_progress is not None:
                on_progress(
                    {
                        "stage": "station_done",
                        "station_idx": idx,
                        "total_stations": total_stations,
                        "reverse_odom_mm": float(cum_reverse_odom),
                        "geometry_valid": sampled.get("geometry_valid"),
                    }
                )

        return stations

    def run_full_calibration(
        self,
        *,
        s_ground_mm: float | None = None,
        skip_board_hover: bool = False,
        output_yaml: str | Path = "calib_mount_a.yaml",
        input_fn: Callable[[str], str] = input,
        on_progress: Callable[[dict[str, Any]], None] | None = None,
        on_frame: Callable[[AlignedRGBD, np.ndarray | None, int, int], None] | None = None,
        abort_check: Callable[[], bool] | None = None,
    ) -> dict[str, Any]:
        """Execute Functions 2 + 3 end-to-end and save `calib_mount_a.yaml`."""
        eff_s_ground = (
            float(s_ground_mm)
            if s_ground_mm is not None
            else self.run_z_touch_ground(input_fn=input_fn)
        )
        hover_info = None
        if not skip_board_hover:
            hover_info = self.run_board_alignment_hover(eff_s_ground, confirm_fn=input_fn)
        else:
            # Ensure top safe home before chassis moves
            self.pen.home_to_top(
                speed_mm_s=self.cfg.retract_speed_mm_s, abort_check=abort_check
            )

        stations = self.run_auto_reverse_sampling(
            input_fn=input_fn,
            on_progress=on_progress,
            on_frame=on_frame,
            abort_check=abort_check,
        )
        calib_res = solve_mount_a_chessboard_extrinsics(
            stations, self.cfg, s_ground_mm=eff_s_ground
        )
        if hover_info is not None:
            calib_res["board_hover_info"] = hover_info
        yaml_path = save_calib_yaml(calib_res, output_yaml)
        calib_res["saved_yaml_path"] = str(yaml_path)
        return calib_res

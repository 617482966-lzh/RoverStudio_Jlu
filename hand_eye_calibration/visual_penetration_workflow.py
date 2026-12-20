# -*- coding: utf-8 -*-
"""Business Module 2: Vision-Guided Auto-Alignment & Two-Stage Penetration Workflow (Function 4).

Pipeline:
1. Load `calib_mount_a.yaml` (`T_C2V`, `s_ground_mm`, `odom_slip_scale`, `board_thickness_mm`).
2. Transform target pixel + 7x7 median depth (150~2000 mm) via `T_C2V` to `{V}`:
   - If |Z_V| > 10.0 mm -> reject as foreign-object occlusion.
   - Otherwise intersect optical ray with Z_V = 0 plane to compute `(dx_mm, dy_mm)` and
     continuously latch target coordinates `(X_O, Y_O)` in odometry frame `{O}`.
3. Segmented closed-loop approach:
   - `dx_mm > 120.0 mm`: drive at `70.0 mm/s` while prioritizing heading correction (`dy_mm -> 0`).
   - `dx_mm <= 120.0 mm`: drop to `20.0 mm/s` creep approach.
   - If target enters near-FOV blind zone (vision lost), compute remaining distance from the
     latched odom anchor and invoke `guarded_chassis.move_linear_distance_mm(...)`.
4. When `hypot(dx_mm, dy_mm) <= 3.0 mm`: brake chassis, freeze vision (`vision_frozen=True` via
   interlock decorator), run two-stage Z plunge:
   - Stage 1: `40.0 mm/s` fast approach to `s_ground_mm - 10.0 mm`.
   - Stage 2: `15.0 mm/s` constant feed to `s_ground_mm + target_depth_mm`
     (`verify` mode default `-2.0 mm` hover for feeler gauge; `work` mode positive penetration +
     `on_sample_callback`).
   - Stage 3: `35.0 mm/s` retract to `0.0 mm`, confirm upper limit triggered, unfreeze & unlock.
"""

from __future__ import annotations

from dataclasses import dataclass
from datetime import datetime, timezone
import logging
import math
from pathlib import Path
import sys
import time
from typing import Any, Callable

import cv2
import numpy as np

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from hand_eye_calibration.adapters import (
    AlignedRGBD,
    CameraAdapter,
    ChassisAdapter,
    ChassisOdomState,
    GuardedChassisController,
    GuardedPenController,
    SafetyInterlockGuard,
)
from hand_eye_calibration.imu_heading import HeadingHoldController
from hand_eye_calibration.calibration_workflow import detect_and_reorder_chessboard_11x8
from hand_eye_calibration.geometry_utils import (
    deproject_pixel_to_cam_mm,
    intersect_ray_with_ground_plane,
    pixel_to_normalized_ray,
    sample_roi_median_depth_mm,
    transform_points,
    validate_se3_transform,
)

logger = logging.getLogger(__name__)


@dataclass
class VisualPenetrationConfig:
    """Configuration for online visual-guided alignment and two-stage plunge."""

    # Foreign-object height guard & depth filtering
    z_occlusion_tol_mm: float = 10.0
    z_anomaly_max_consecutive: int = 3
    require_depth_for_guard: bool = True
    depth_roi_size: int = 7
    min_roi_valid_pixels: int = 10
    depth_min_mm: float = 150.0
    depth_max_mm: float = 2000.0
    max_roi_mad_mm: float = 15.0

    # Segmented chassis approach
    fast_approach_thresh_mm: float = 120.0
    fast_approach_speed_mm_s: float = 70.0
    creep_speed_mm_s: float = 20.0
    min_creep_speed_mm_s: float = 8.0
    max_wz_rad_s: float = 0.06
    kp_yaw: float = 0.85
    arrival_radial_tol_mm: float = 3.0
    blind_zone_max_move_mm: float = 450.0
    control_period_s: float = 0.05
    brake_settle_s: float = 0.3

    # Two-stage Z-axis plunge profile
    fast_clearance_mm: float = 10.0
    fast_plunge_speed_mm_s: float = 40.0
    work_feed_speed_mm_s: float = 15.0
    retract_speed_mm_s: float = 35.0
    mode: str = "verify"  # 'verify' | 'work'
    target_depth_mm: float = -2.0  # negative = above ground hover; positive = below ground
    max_work_depth_mm: float = 150.0

    def validate(self) -> None:
        if self.mode not in ("verify", "work"):
            raise ValueError(f"Unsupported mode '{self.mode}'; expected 'verify' or 'work'.")
        if self.mode == "verify" and self.target_depth_mm >= 0.0:
            raise ValueError(
                f"verify mode requires target_depth_mm < 0 (hover above ground), got {self.target_depth_mm}."
            )
        if self.mode == "work":
            if self.target_depth_mm <= 0.0 or self.target_depth_mm > self.max_work_depth_mm:
                raise ValueError(
                    f"work mode requires 0 < target_depth_mm <= {self.max_work_depth_mm}, "
                    f"got {self.target_depth_mm}."
                )
        if self.fast_approach_speed_mm_s > 100.0:
            raise ValueError("Chassis firmware limits max speed to 100 mm/s (0.1 m/s).")


class VisualGuidedPenetrationWorkflow:
    """Function 4 closed-loop visual tracking, odom blind-zone completion & 2-stage plunge."""

    def __init__(
        self,
        *,
        calib_data: dict[str, Any],
        chassis: GuardedChassisController,
        pen: GuardedPenController,
        camera: CameraAdapter,
        guard: SafetyInterlockGuard,
        cfg: VisualPenetrationConfig | None = None,
        pixel_locator: Callable[[AlignedRGBD], tuple[float, float] | None] | None = None,
        step_hook: Callable[[float], None] | None = None,
    ) -> None:
        self.calib = dict(calib_data)
        self.T_C2V = np.asarray(self.calib["T_C2V"], dtype=np.float64)
        validate_se3_transform(self.T_C2V, tol=1e-6)
        if self.T_C2V[2, 3] <= 0.0:
            raise ValueError(f"Invalid calib T_C2V: camera height t_z={self.T_C2V[2, 3]:.2f} <= 0.")
        self.T_C2V.setflags(write=False)

        if self.calib.get("s_ground_mm") is None:
            raise ValueError("calib_mount_a.yaml must include calibrated s_ground_mm.")
        self.s_ground_mm = float(self.calib["s_ground_mm"])
        self.odom_slip_scale = float(self.calib.get("odom_slip_scale", 1.0))

        self.chassis = chassis
        self.pen = pen
        self.camera = camera
        self.guard = guard
        self.cfg = cfg or VisualPenetrationConfig()
        self.cfg.validate()
        self.pixel_locator = pixel_locator or self._default_c7_locator
        self.step_hook = step_hook

        self.latched_target_o_xy: np.ndarray | None = None
        self.anomaly_events: list[dict[str, Any]] = []
        self.consecutive_anomalies = 0
        self.approach_log: list[dict[str, Any]] = []

    @staticmethod
    def _default_c7_locator(rgbd: AlignedRGBD) -> tuple[float, float] | None:
        det = detect_and_reorder_chessboard_11x8(rgbd.color_bgr, cols=11, rows=8)
        if det is None:
            return None
        grid, _ = det
        uv = grid[0, 7]
        return float(uv[0]), float(uv[1])

    def _wait_step(self, dt_s: float) -> None:
        if self.step_hook is not None:
            self.step_hook(dt_s)
        else:
            time.sleep(dt_s)

    @staticmethod
    def _vehicle_to_odom(pt_v_xy: tuple[float, float], odom: ChassisOdomState) -> np.ndarray:
        c = math.cos(odom.yaw_rad)
        s = math.sin(odom.yaw_rad)
        xw = odom.x_mm + pt_v_xy[0] * c - pt_v_xy[1] * s
        yw = odom.y_mm + pt_v_xy[0] * s + pt_v_xy[1] * c
        return np.array([xw, yw], dtype=np.float64)

    @staticmethod
    def _odom_to_vehicle(pt_o_xy: np.ndarray, odom: ChassisOdomState) -> tuple[float, float]:
        dx = float(pt_o_xy[0]) - odom.x_mm
        dy = float(pt_o_xy[1]) - odom.y_mm
        c = math.cos(odom.yaw_rad)
        s = math.sin(odom.yaw_rad)
        xv = dx * c + dy * s
        yv = -dx * s + dy * c
        return xv, yv

    def estimate_target_dx_dy(
        self,
        rgbd: AlignedRGBD,
        target_uv: tuple[float, float] | None,
    ) -> dict[str, Any]:
        """Convert target pixel & 7x7 depth via T_C2V, run ±10mm guard, and intersect Z_V=0."""
        if self.guard.vision_frozen:
            return {"accepted": False, "frozen": True, "anomaly": False, "reason": "vision_frozen"}
        if target_uv is None:
            return {
                "accepted": False,
                "frozen": False,
                "anomaly": False,
                "reason": "target_lost_or_occluded",
            }

        u, v = float(target_uv[0]), float(target_uv[1])
        intr = rgbd.to_intrinsics()
        med_d, stats = sample_roi_median_depth_mm(
            rgbd.depth_mm,
            u,
            v,
            roi_size=self.cfg.depth_roi_size,
            min_mm=self.cfg.depth_min_mm,
            max_mm=self.cfg.depth_max_mm,
            min_valid_pixels=self.cfg.min_roi_valid_pixels,
            max_mad_mm=self.cfg.max_roi_mad_mm,
        )
        z_dev_mm = 0.0
        if med_d is None:
            if self.cfg.require_depth_for_guard:
                return {
                    "accepted": False,
                    "frozen": False,
                    "anomaly": False,
                    "reason": f"depth_invalid:{stats['reason']}",
                }
        else:
            p_c = deproject_pixel_to_cam_mm(u, v, med_d, intr)
            p_v_rgbd = transform_points(self.T_C2V, p_c)
            z_dev_mm = float(p_v_rgbd[2])
            if abs(z_dev_mm) > self.cfg.z_occlusion_tol_mm:
                self.consecutive_anomalies += 1
                ev = {
                    "timestamp_s": rgbd.timestamp_s,
                    "frame_number": rgbd.frame_number,
                    "uv_px": [u, v],
                    "z_v_mm": z_dev_mm,
                    "z_dev_mm": abs(z_dev_mm),
                    "consecutive": self.consecutive_anomalies,
                }
                self.anomaly_events.append(ev)
                return {
                    "accepted": False,
                    "frozen": False,
                    "anomaly": True,
                    "z_dev_mm": abs(z_dev_mm),
                    "reason": f"foreign_object_height_occlusion(|Z_V|={abs(z_dev_mm):.2f} > {self.cfg.z_occlusion_tol_mm:.1f} mm)",
                }

        ray_res = intersect_ray_with_ground_plane(u, v, intr, self.T_C2V)
        if not ray_res["valid"]:
            return {
                "accepted": False,
                "frozen": False,
                "anomaly": False,
                "reason": ray_res["reason"],
            }

        self.consecutive_anomalies = 0
        pt_v = ray_res["pt_v_mm"]
        return {
            "accepted": True,
            "frozen": False,
            "anomaly": False,
            "dx_mm": float(pt_v[0]),
            "dy_mm": float(pt_v[1]),
            "z_dev_mm": z_dev_mm,
            "uv_px": (u, v),
            "depth_mm": med_d,
            "reason": "ok",
        }

    def compute_segmented_velocity_cmd(
        self,
        dx_mm: float,
        dy_mm: float,
    ) -> tuple[float, float, str]:
        """Compute segmented speed: >120mm -> 70mm/s (heading priority); <=120mm -> 20mm/s creep."""
        heading_err = math.atan2(dy_mm, max(abs(dx_mm), 40.0)) if dx_mm >= 0.0 else 0.0
        wz = max(-self.cfg.max_wz_rad_s, min(self.cfg.max_wz_rad_s, self.cfg.kp_yaw * heading_err))

        if dx_mm > self.cfg.fast_approach_thresh_mm:
            # Prioritize heading alignment while driving at 70 mm/s fast approach
            heading_scale = max(0.35, math.cos(min(abs(heading_err), 1.0)))
            vx_mm_s = math.copysign(self.cfg.fast_approach_speed_mm_s * heading_scale, dx_mm)
            regime = "FAST_70MM_S"
        else:
            # Creep stage <= 120 mm: nominal 20 mm/s, gentle taper in final millimeters
            creep_mag = min(self.cfg.creep_speed_mm_s, max(self.cfg.min_creep_speed_mm_s, abs(dx_mm) * 0.9))
            vx_mm_s = math.copysign(creep_mag, dx_mm)
            regime = "CREEP_20MM_S"

        return vx_mm_s, wz, regime

    def run(
        self,
        *,
        max_steps: int = 1000,
        hover_confirm_fn: Callable[[float], Any] | None = None,
        on_sample_callback: Callable[[dict[str, Any]], Any] | None = None,
        on_progress: Callable[[dict[str, Any]], None] | None = None,
        on_frame: Callable[[AlignedRGBD, tuple[float, float] | None, dict[str, Any]], None] | None = None,
        abort_check: Callable[[], bool] | None = None,
    ) -> dict[str, Any]:
        """Execute full online visual alignment, blind-zone completion, and two-stage plunge."""
        self.cfg.validate()
        # Ensure chassis starts with penetrometer safely at top zero
        self.guard.assert_chassis_move_allowed("online_start")

        def _emit(stage: str, **extra: Any) -> None:
            if on_progress is None:
                return
            payload = {
                "stage": stage,
                "latched": self.latched_target_o_xy is not None,
                "vision_frozen": bool(self.guard.vision_frozen),
                **extra,
            }
            on_progress(payload)

        arrived = False
        blind_moves: list[dict[str, Any]] = []
        final_dx_mm = float("inf")
        final_dy_mm = float("inf")

        for step_idx in range(int(max_steps)):
            if abort_check is not None and abort_check():
                self.chassis.brake_and_lock(settle_s=0.0)
                raise RuntimeError("Visual penetration workflow aborted by emergency stop.")
            odom = self.chassis.get_odom_state()
            rgbd = self.camera.get_aligned_rgbd()
            uv = self.pixel_locator(rgbd)
            est = self.estimate_target_dx_dy(rgbd, uv)
            if on_frame is not None:
                on_frame(rgbd, uv, est)

            if est["accepted"]:
                dx_mm = est["dx_mm"]
                dy_mm = est["dy_mm"]
                if odom.valid:
                    self.latched_target_o_xy = self._vehicle_to_odom((dx_mm, dy_mm), odom)
                source = "VISION_RAY_PLANE"
            elif est.get("anomaly"):
                self.chassis.brake_and_lock(settle_s=0.0)
                _emit(
                    "anomaly_guard",
                    step=step_idx,
                    z_dev_mm=est.get("z_dev_mm"),
                    reason=est.get("reason"),
                )
                if self.consecutive_anomalies >= self.cfg.z_anomaly_max_consecutive:
                    raise RuntimeError(f"Aborted by ±10 mm occlusion guard: {est['reason']}")
                self._wait_step(self.cfg.control_period_s)
                continue
            elif self.latched_target_o_xy is not None and odom.valid:
                # Vision lost in blind zone -> execute remaining distance via latched odom + fixed linear move
                dx_rem, dy_rem = self._odom_to_vehicle(self.latched_target_o_xy, odom)
                if abs(dx_rem) > self.cfg.blind_zone_max_move_mm:
                    self.chassis.brake_and_lock(settle_s=0.0)
                    raise RuntimeError(
                        f"Blind-zone remaining distance {dx_rem:.1f} mm exceeds limit "
                        f"{self.cfg.blind_zone_max_move_mm:.1f} mm."
                    )
                if math.hypot(dx_rem, dy_rem) <= self.cfg.arrival_radial_tol_mm:
                    final_dx_mm, final_dy_mm = dx_rem, dy_rem
                    arrived = True
                    break
                _emit(
                    "blind_zone_move",
                    step=step_idx,
                    dx_mm=dx_rem,
                    dy_mm=dy_rem,
                    radial_err_mm=math.hypot(dx_rem, dy_rem),
                    regime="BLIND_ODOM",
                )
                move_res = self.chassis.move_linear_distance_mm(
                    dx_rem,
                    speed_mm_s=self.cfg.creep_speed_mm_s,
                    pos_tol_mm=min(1.5, self.cfg.arrival_radial_tol_mm * 0.5),
                    settle_s=self.cfg.brake_settle_s,
                    abort_check=abort_check,
                )
                blind_moves.append({"step": step_idx, "dx_rem_cmd_mm": dx_rem, **move_res})
                odom_after = self.chassis.get_odom_state()
                dx_after, dy_after = self._odom_to_vehicle(self.latched_target_o_xy, odom_after)
                final_dx_mm, final_dy_mm = dx_after, dy_after
                if abs(dx_after) <= self.cfg.arrival_radial_tol_mm:
                    arrived = True
                    break
                continue
            else:
                self.chassis.brake_and_lock(settle_s=0.0)
                _emit("searching_target", step=step_idx, reason=est.get("reason"))
                self._wait_step(self.cfg.control_period_s)
                continue

            final_dx_mm, final_dy_mm = dx_mm, dy_mm
            radial_err = math.hypot(dx_mm, dy_mm)
            if radial_err <= self.cfg.arrival_radial_tol_mm:
                arrived = True
                break

            vx_mm_s, wz_rad_s, regime = self.compute_segmented_velocity_cmd(dx_mm, dy_mm)
            self.approach_log.append(
                {
                    "step": step_idx,
                    "source": source,
                    "regime": regime,
                    "dx_mm": dx_mm,
                    "dy_mm": dy_mm,
                    "vx_mm_s": vx_mm_s,
                    "wz_rad_s": wz_rad_s,
                }
            )
            _emit(
                "approaching",
                step=step_idx,
                dx_mm=dx_mm,
                dy_mm=dy_mm,
                radial_err_mm=radial_err,
                z_dev_mm=est.get("z_dev_mm", 0.0),
                regime=regime,
                vx_mm_s=vx_mm_s,
                wz_rad_s=wz_rad_s,
            )
            self.chassis.set_velocity_mm_s(vx_mm_s, wz_rad_s, duration_s=0.6)
            self._wait_step(self.cfg.control_period_s)

        self.chassis.brake_and_lock(settle_s=self.cfg.brake_settle_s)
        if not arrived:
            raise TimeoutError(
                f"Online alignment did not converge within {max_steps} steps "
                f"(last dx={final_dx_mm:.2f}, dy={final_dy_mm:.2f})."
            )

        _emit(
            "arrived_braked",
            dx_mm=float(final_dx_mm),
            dy_mm=float(final_dy_mm),
            radial_err_mm=float(math.hypot(final_dx_mm, final_dy_mm)),
            vx_mm_s=0.0,
            wz_rad_s=0.0,
        )

        # Two-stage plunge protected by @require_chassis_stopped_and_freeze_vision
        stage1_target_mm = self.s_ground_mm - float(self.cfg.fast_clearance_mm)
        final_target_mm = self.s_ground_mm + float(self.cfg.target_depth_mm)
        if stage1_target_mm <= 0.0 or final_target_mm <= 0.0:
            raise ValueError(
                f"Invalid plunge targets: stage1={stage1_target_mm:.2f}, final={final_target_mm:.2f}"
            )

        sample_result = None
        try:
            if abort_check is not None and abort_check():
                raise RuntimeError("Plunge aborted by emergency stop.")
            _emit("plunge_stage1_fast", z_mm=float(self.pen.read_status().position_mm or 0.0), target_mm=stage1_target_mm)
            z_after_fast = self.pen.move_to_position_mm(
                stage1_target_mm,
                speed_mm_s=self.cfg.fast_plunge_speed_mm_s,
                abort_check=abort_check,
            )
            frozen_after_fast = self.guard.vision_frozen

            if abort_check is not None and abort_check():
                raise RuntimeError("Plunge aborted by emergency stop.")
            _emit("plunge_stage2_feed", z_mm=float(z_after_fast), target_mm=final_target_mm)
            z_after_work = self.pen.move_to_position_mm(
                final_target_mm,
                speed_mm_s=self.cfg.work_feed_speed_mm_s,
                abort_check=abort_check,
            )

            if self.cfg.mode == "verify":
                _emit("hover_waiting", z_mm=float(z_after_work), clearance_mm=float(self.s_ground_mm - z_after_work))
                if hover_confirm_fn is not None:
                    hover_confirm_fn(z_after_work)
            else:
                _emit("work_sampling", z_mm=float(z_after_work))
                sample_ctx = {
                    "mode": "work",
                    "s_ground_mm": self.s_ground_mm,
                    "target_depth_mm": self.cfg.target_depth_mm,
                    "actual_z_mm": z_after_work,
                    "final_dx_mm": final_dx_mm,
                    "final_dy_mm": final_dy_mm,
                    "timestamp_iso": datetime.now(timezone.utc).isoformat(),
                }
                if on_sample_callback is not None:
                    sample_result = on_sample_callback(sample_ctx)

            if abort_check is not None and abort_check():
                raise RuntimeError("Plunge retract aborted by emergency stop.")
            _emit("retracting_to_top", z_mm=float(z_after_work))
            top_status = self.pen.home_to_top(
                speed_mm_s=self.cfg.retract_speed_mm_s,
                abort_check=abort_check,
            )
            _emit("completed", z_mm=float(top_status.position_mm or 0.0))
        except Exception:
            self.pen.emergency_stop()
            raise

        return {
            "status": "completed",
            "mode": self.cfg.mode,
            "s_ground_mm": self.s_ground_mm,
            "target_depth_mm": self.cfg.target_depth_mm,
            "final_dx_mm": float(final_dx_mm),
            "final_dy_mm": float(final_dy_mm),
            "final_radial_err_mm": float(math.hypot(final_dx_mm, final_dy_mm)),
            "blind_moves": blind_moves,
            "anomaly_events": self.anomaly_events,
            "approach_steps": len(self.approach_log),
            "plunge": {
                "stage1_target_mm": float(stage1_target_mm),
                "z_after_fast_mm": float(z_after_fast),
                "final_target_mm": float(final_target_mm),
                "z_after_work_mm": float(z_after_work),
                "clearance_above_ground_mm": float(self.s_ground_mm - z_after_work),
                "vision_frozen_during_plunge": bool(frozen_after_fast),
                "vision_frozen_after_retract": bool(self.guard.vision_frozen),
                "top_upper_limit_triggered": bool(top_status.upper_limit_triggered),
                "top_position_mm": top_status.position_mm,
            },
            "sample_callback_result": sample_result,
            "timestamp_iso": datetime.now(timezone.utc).isoformat(),
        }


def detect_calibration_board_in_frame(
    rgbd: AlignedRGBD,
    *,
    pattern_cols: int = 11,
    pattern_rows: int = 8,
    square_size_mm: float = 20.0,
    calib_data: dict[str, Any] | None = None,
    depth_roi_size: int = 7,
) -> dict[str, Any]:
    """Step 1: Detect the GP290 chessboard in an aligned RGB-D frame and summarize 3D bounds."""
    det = detect_and_reorder_chessboard_11x8(
        rgbd.color_bgr,
        cols=int(pattern_cols),
        rows=int(pattern_rows),
    )
    if det is None:
        return {
            "detected": False,
            "frame_number": int(rgbd.frame_number),
            "timestamp_s": float(rgbd.timestamp_s),
            "pattern_cols": int(pattern_cols),
            "pattern_rows": int(pattern_rows),
            "square_size_mm": float(square_size_mm),
            "corner_count": 0,
            "grid": None,
            "board_bbox_px": None,
            "center_uv": None,
            "center_depth_mm": None,
            "valid_sample_depths": [],
            "board_x_range_v_mm": None,
            "board_center_v_mm": None,
            "reason": "chessboard_not_detected",
        }

    grid, _ = det
    rows, cols = int(grid.shape[0]), int(grid.shape[1])
    corner_count = rows * cols
    board_bbox_px = [
        float(np.min(grid[:, :, 0])),
        float(np.min(grid[:, :, 1])),
        float(np.max(grid[:, :, 0])),
        float(np.max(grid[:, :, 1])),
    ]
    center_uv = (
        float(np.mean(grid[:, :, 0])),
        float(np.mean(grid[:, :, 1])),
    )

    rep_rc = [
        (0, 0),
        (0, cols - 1),
        (rows - 1, 0),
        (rows - 1, cols - 1),
        (rows // 2, cols // 2),
    ]
    valid_sample_depths: list[float] = []
    center_depth_mm: float | None = None
    if rgbd.depth_mm is not None:
        for idx, (rr, cc) in enumerate(rep_rc):
            ru, rv = float(grid[rr, cc, 0]), float(grid[rr, cc, 1])
            med_d, _ = sample_roi_median_depth_mm(
                rgbd.depth_mm,
                ru,
                rv,
                roi_size=int(depth_roi_size),
                min_mm=150.0,
                max_mm=2000.0,
                min_valid_pixels=10,
                max_mad_mm=15.0,
            )
            if med_d is not None:
                valid_sample_depths.append(float(med_d))
                if idx == 4:
                    center_depth_mm = float(med_d)
        if center_depth_mm is None:
            med_c, _ = sample_roi_median_depth_mm(
                rgbd.depth_mm,
                center_uv[0],
                center_uv[1],
                roi_size=int(depth_roi_size),
                min_mm=150.0,
                max_mm=2000.0,
                min_valid_pixels=10,
                max_mad_mm=15.0,
            )
            if med_c is not None:
                center_depth_mm = float(med_c)

    board_x_range_v_mm: list[float] | None = None
    board_center_v_mm: list[float] | None = None
    if calib_data is not None and "T_C2V" in calib_data:
        try:
            T_C2V = np.asarray(calib_data["T_C2V"], dtype=np.float64)
            validate_se3_transform(T_C2V, tol=1e-6)
            plane_z_mm = float(calib_data.get("board_thickness_mm") or 0.0)
            intr = rgbd.to_intrinsics()
            corner_xs: list[float] = []
            for rr, cc in rep_rc[:4]:
                ray_r = intersect_ray_with_ground_plane(
                    float(grid[rr, cc, 0]),
                    float(grid[rr, cc, 1]),
                    intr,
                    T_C2V,
                    plane_z_mm=plane_z_mm,
                )
                if ray_r["valid"]:
                    corner_xs.append(float(ray_r["pt_v_mm"][0]))
            if corner_xs:
                board_x_range_v_mm = [min(corner_xs), max(corner_xs)]
            center_ray = intersect_ray_with_ground_plane(
                center_uv[0],
                center_uv[1],
                intr,
                T_C2V,
                plane_z_mm=plane_z_mm,
            )
            if center_ray["valid"]:
                pt_c_v = center_ray["pt_v_mm"]
                board_center_v_mm = [float(pt_c_v[0]), float(pt_c_v[1]), float(pt_c_v[2])]
        except Exception:
            board_x_range_v_mm = None
            board_center_v_mm = None

    return {
        "detected": True,
        "frame_number": int(rgbd.frame_number),
        "timestamp_s": float(rgbd.timestamp_s),
        "pattern_cols": cols,
        "pattern_rows": rows,
        "square_size_mm": float(square_size_mm),
        "corner_count": corner_count,
        "grid": grid,
        "board_bbox_px": board_bbox_px,
        "center_uv": center_uv,
        "center_depth_mm": center_depth_mm,
        "valid_sample_depths": valid_sample_depths,
        "board_x_range_v_mm": board_x_range_v_mm,
        "board_center_v_mm": board_center_v_mm,
        "reason": "ok",
    }


def select_board_target(
    detection: dict[str, Any] | None,
    *,
    kind: str = "corner",
    row: int | None = None,
    col: int | None = None,
    u: float | None = None,
    v: float | None = None,
    snap_corner: bool = True,
    snap_radius_px: float = 25.0,
) -> dict[str, Any]:
    """Step 2: Select a chessboard corner or arbitrary board pixel target (with optional snap)."""
    raw_grid = detection.get("grid") if (detection is not None and detection.get("detected")) else None
    grid = np.asarray(raw_grid, dtype=np.float64) if raw_grid is not None else None

    if kind == "corner":
        if grid is None or grid.ndim != 3 or grid.shape[2] != 2:
            return {
                "valid": False,
                "kind": "corner",
                "row": row,
                "col": col,
                "u": None,
                "v": None,
                "uv_px": None,
                "label": None,
                "on_board": False,
                "snapped_from_uv": None,
                "snap_dist_px": None,
                "reason": "board_not_detected",
            }
        if row is None or col is None:
            return {
                "valid": False,
                "kind": "corner",
                "row": row,
                "col": col,
                "u": None,
                "v": None,
                "uv_px": None,
                "label": None,
                "on_board": False,
                "snapped_from_uv": None,
                "snap_dist_px": None,
                "reason": "missing_row_col",
            }
        r_i, c_i = int(row), int(col)
        rows, cols = grid.shape[:2]
        if not (0 <= r_i < rows and 0 <= c_i < cols):
            return {
                "valid": False,
                "kind": "corner",
                "row": r_i,
                "col": c_i,
                "u": None,
                "v": None,
                "uv_px": None,
                "label": None,
                "on_board": False,
                "snapped_from_uv": None,
                "snap_dist_px": None,
                "reason": "corner_index_out_of_range",
            }
        tu, tv = float(grid[r_i, c_i, 0]), float(grid[r_i, c_i, 1])
        lbl = f"C{c_i}(r{r_i},c{c_i})" if r_i == 0 else f"角点(r{r_i},c{c_i})"
        return {
            "valid": True,
            "kind": "corner",
            "row": r_i,
            "col": c_i,
            "u": tu,
            "v": tv,
            "uv_px": (tu, tv),
            "label": lbl,
            "on_board": True,
            "snapped_from_uv": None,
            "snap_dist_px": 0.0,
            "reason": "ok",
        }

    if kind == "pixel":
        if u is None or v is None or (not math.isfinite(float(u))) or (not math.isfinite(float(v))):
            return {
                "valid": False,
                "kind": "pixel",
                "row": None,
                "col": None,
                "u": u,
                "v": v,
                "uv_px": None,
                "label": None,
                "on_board": False,
                "snapped_from_uv": None,
                "snap_dist_px": None,
                "reason": "invalid_pixel_coords",
            }
        fu, fv = float(u), float(v)
        on_board = False
        if grid is not None and grid.ndim == 3 and grid.shape[2] == 2 and grid.size > 0:
            if snap_corner:
                dists = np.hypot(grid[:, :, 0] - fu, grid[:, :, 1] - fv)
                r_i, c_i = np.unravel_index(int(np.argmin(dists)), dists.shape)
                min_d = float(dists[r_i, c_i])
                if min_d <= float(snap_radius_px):
                    tu, tv = float(grid[r_i, c_i, 0]), float(grid[r_i, c_i, 1])
                    lbl = f"C{c_i}(r{r_i},c{c_i})" if r_i == 0 else f"角点(r{r_i},c{c_i})"
                    return {
                        "valid": True,
                        "kind": "corner",
                        "row": int(r_i),
                        "col": int(c_i),
                        "u": tu,
                        "v": tv,
                        "uv_px": (tu, tv),
                        "label": lbl,
                        "on_board": True,
                        "snapped_from_uv": (fu, fv),
                        "snap_dist_px": min_d,
                        "reason": "ok",
                    }
            poly = np.array(
                [grid[0, 0], grid[0, -1], grid[-1, -1], grid[-1, 0]],
                dtype=np.float32,
            )
            signed_dist = float(cv2.pointPolygonTest(poly, (fu, fv), True))
            on_board = bool(signed_dist >= -30.0)

        return {
            "valid": True,
            "kind": "pixel",
            "row": None,
            "col": None,
            "u": fu,
            "v": fv,
            "uv_px": (fu, fv),
            "label": f"像素({fu:.1f},{fv:.1f})",
            "on_board": on_board,
            "snapped_from_uv": None,
            "snap_dist_px": None,
            "reason": "ok",
        }

    return {
        "valid": False,
        "kind": str(kind),
        "row": row,
        "col": col,
        "u": u,
        "v": v,
        "uv_px": None,
        "label": None,
        "on_board": False,
        "snapped_from_uv": None,
        "snap_dist_px": None,
        "reason": f"unsupported_target_kind:{kind}",
    }


def compute_board_target_in_vehicle(
    u: float,
    v: float,
    rgbd: AlignedRGBD,
    calib_data: dict[str, Any],
    *,
    use_board_plane: bool = True,
    z_occlusion_tol_mm: float = 10.0,
    depth_roi_size: int = 7,
    xyz_source: str = "ray_plane",
) -> dict[str, Any]:
    """Resolve pixel `(u, v)` into `{C}` and `{V}` (`dx_mm, dy_mm, dz_mm`) coordinates."""
    if xyz_source not in ("ray_plane", "rgbd_3d"):
        raise ValueError(f"Unsupported xyz_source '{xyz_source}'; expected 'ray_plane' or 'rgbd_3d'.")

    T_C2V = np.asarray(calib_data["T_C2V"], dtype=np.float64)
    validate_se3_transform(T_C2V, tol=1e-6)
    plane_z_mm = float(calib_data.get("board_thickness_mm") or 0.0) if use_board_plane else 0.0
    intr = rgbd.to_intrinsics()

    med_d: float | None = None
    z_dev_mm: float | None = None
    occ_warn = False
    p_cam_rgbd_mm: list[float] | None = None
    p_vehicle_rgbd_mm: list[float] | None = None
    if rgbd.depth_mm is not None:
        med_d, _stats = sample_roi_median_depth_mm(
            rgbd.depth_mm,
            float(u),
            float(v),
            roi_size=int(depth_roi_size),
            min_mm=150.0,
            max_mm=2000.0,
            min_valid_pixels=10,
            max_mad_mm=15.0,
        )
        if med_d is not None:
            p_c = deproject_pixel_to_cam_mm(float(u), float(v), med_d, intr)
            p_v = transform_points(T_C2V, p_c)
            p_cam_rgbd_mm = [float(p_c[0]), float(p_c[1]), float(p_c[2])]
            p_vehicle_rgbd_mm = [float(p_v[0]), float(p_v[1]), float(p_v[2])]
            z_dev_mm = float(p_v[2]) - plane_z_mm
            occ_warn = abs(z_dev_mm) > float(z_occlusion_tol_mm)

    ray_res = intersect_ray_with_ground_plane(
        float(u), float(v), intr, T_C2V, plane_z_mm=plane_z_mm
    )
    p_cam_ray_mm: list[float] | None = None
    p_vehicle_ray_mm: list[float] | None = None
    if ray_res["valid"]:
        ray_c = pixel_to_normalized_ray(float(u), float(v), intr)
        ray_c_unit = ray_c / float(np.linalg.norm(ray_c))
        p_c_ray = ray_c_unit * float(ray_res["lambda_mm"])
        pt_v = ray_res["pt_v_mm"]
        p_cam_ray_mm = [float(p_c_ray[0]), float(p_c_ray[1]), float(p_c_ray[2])]
        p_vehicle_ray_mm = [float(pt_v[0]), float(pt_v[1]), float(pt_v[2])]

    if xyz_source == "ray_plane":
        if not ray_res["valid"] or p_vehicle_ray_mm is None or p_cam_ray_mm is None:
            return {
                "valid": False,
                "dx_mm": None,
                "dy_mm": None,
                "dz_mm": None,
                "plane_z_mm": plane_z_mm,
                "uv_px": (float(u), float(v)),
                "depth_mm": med_d,
                "z_dev_mm": z_dev_mm,
                "occlusion_warning": occ_warn,
                "xyz_source": xyz_source,
                "p_cam_mm": None,
                "p_vehicle_mm": None,
                "p_cam_ray_mm": None,
                "p_vehicle_ray_mm": None,
                "p_cam_rgbd_mm": p_cam_rgbd_mm,
                "p_vehicle_rgbd_mm": p_vehicle_rgbd_mm,
                "reason": str(ray_res["reason"]),
            }
        p_cam_mm = p_cam_ray_mm
        p_vehicle_mm = p_vehicle_ray_mm
    else:
        if p_vehicle_rgbd_mm is None or p_cam_rgbd_mm is None:
            return {
                "valid": False,
                "dx_mm": None,
                "dy_mm": None,
                "dz_mm": None,
                "plane_z_mm": plane_z_mm,
                "uv_px": (float(u), float(v)),
                "depth_mm": med_d,
                "z_dev_mm": z_dev_mm,
                "occlusion_warning": occ_warn,
                "xyz_source": xyz_source,
                "p_cam_mm": None,
                "p_vehicle_mm": None,
                "p_cam_ray_mm": p_cam_ray_mm,
                "p_vehicle_ray_mm": p_vehicle_ray_mm,
                "p_cam_rgbd_mm": None,
                "p_vehicle_rgbd_mm": None,
                "reason": "depth_invalid_for_rgbd_3d",
            }
        p_cam_mm = p_cam_rgbd_mm
        p_vehicle_mm = p_vehicle_rgbd_mm

    return {
        "valid": True,
        "dx_mm": float(p_vehicle_mm[0]),
        "dy_mm": float(p_vehicle_mm[1]),
        "dz_mm": float(p_vehicle_mm[2]),
        "plane_z_mm": plane_z_mm,
        "uv_px": (float(u), float(v)),
        "depth_mm": med_d,
        "z_dev_mm": z_dev_mm,
        "occlusion_warning": occ_warn,
        "xyz_source": xyz_source,
        "p_cam_mm": p_cam_mm,
        "p_vehicle_mm": p_vehicle_mm,
        "p_cam_ray_mm": p_cam_ray_mm,
        "p_vehicle_ray_mm": p_vehicle_ray_mm,
        "p_cam_rgbd_mm": p_cam_rgbd_mm,
        "p_vehicle_rgbd_mm": p_vehicle_rgbd_mm,
        "reason": "ok",
    }


def compute_target_xyz_and_chassis_displacement(
    u: float,
    v: float,
    rgbd: AlignedRGBD,
    calib_data: dict[str, Any],
    *,
    xyz_source: str = "ray_plane",
    use_board_plane: bool = True,
    probe_z_mm: float | None = None,
    chassis_speed_mm_s: float = 25.0,
    pos_tol_mm: float = 2.0,
) -> dict[str, Any]:
    """Step 3: Compute 3D XYZ displacement in {C}/{V} and convert to longitudinal chassis X move."""
    base = compute_board_target_in_vehicle(
        u,
        v,
        rgbd,
        calib_data,
        use_board_plane=use_board_plane,
        xyz_source=xyz_source,
    )
    if not base["valid"]:
        return {
            **base,
            "camera_xyz_mm": None,
            "vehicle_xyz_mm": None,
            "probe_to_target_xyz_mm": None,
            "chassis_displacement_mm": None,
            "direction_label": "无效",
            "lateral_residual_mm": None,
            "estimated_time_s": None,
            "probe_drop_ref_mm": None,
            "probe_remaining_drop_mm": None,
        }

    cam_xyz = [float(x) for x in base["p_cam_mm"]]
    veh_xyz = [float(x) for x in base["p_vehicle_mm"]]
    dx_mm, dy_mm, dz_mm = veh_xyz[0], veh_xyz[1], veh_xyz[2]
    s_ground_raw = calib_data.get("s_ground_mm")
    probe_drop_ref_mm = (float(s_ground_raw) - dz_mm) if s_ground_raw is not None else None
    probe_remaining_drop_mm = (
        (probe_drop_ref_mm - float(probe_z_mm))
        if (probe_drop_ref_mm is not None and probe_z_mm is not None)
        else None
    )
    if abs(dx_mm) <= float(pos_tol_mm):
        dir_lbl = "已对齐 (0)"
    elif dx_mm > 0.0:
        dir_lbl = "前进 (+X)"
    else:
        dir_lbl = "后退 (-X)"
    est_time_s = abs(dx_mm) / max(abs(float(chassis_speed_mm_s)), 1.0)

    return {
        **base,
        "camera_xyz_mm": cam_xyz,
        "vehicle_xyz_mm": veh_xyz,
        "probe_to_target_xyz_mm": [dx_mm, dy_mm, dz_mm],
        "chassis_displacement_mm": dx_mm,
        "direction_label": dir_lbl,
        "lateral_residual_mm": dy_mm,
        "estimated_time_s": est_time_s,
        "probe_drop_ref_mm": probe_drop_ref_mm,
        "probe_remaining_drop_mm": probe_remaining_drop_mm,
    }


@dataclass
class LongitudinalPositioningConfig:
    """Configuration for X-only (longitudinal) chassis positioning without Z motion."""

    execution_mode: str = "distance_only"  # 'distance_only' | 'visual_x_closed_loop'
    speed_mm_s: float = 25.0
    pos_tol_mm: float = 2.0
    max_move_mm: float = 5000.0
    use_imu_heading: bool = False
    control_period_s: float = 0.05
    brake_settle_s: float = 0.3
    wrong_dir_guard_mm: float = 12.0
    pattern_cols: int = 11
    pattern_rows: int = 8

    def validate(self) -> None:
        if self.execution_mode not in ("distance_only", "visual_x_closed_loop"):
            raise ValueError(
                f"Unsupported execution_mode '{self.execution_mode}'; "
                "expected 'distance_only' or 'visual_x_closed_loop'."
            )
        if not math.isfinite(self.speed_mm_s) or not (0.0 < self.speed_mm_s <= 100.0):
            raise ValueError(f"speed_mm_s must be in (0, 100], got {self.speed_mm_s}.")
        if not math.isfinite(self.pos_tol_mm) or self.pos_tol_mm <= 0.0:
            raise ValueError(f"pos_tol_mm must be > 0, got {self.pos_tol_mm}.")
        if not math.isfinite(self.max_move_mm) or self.max_move_mm <= 0.0:
            raise ValueError(f"max_move_mm must be > 0, got {self.max_move_mm}.")


class LongitudinalTargetPositioningWorkflow:
    """Drive rover longitudinally (X-only, wz=0 unless IMU straight-hold) to target board position."""

    def __init__(
        self,
        *,
        calib_data: dict[str, Any],
        chassis: ChassisAdapter | GuardedChassisController,
        camera: CameraAdapter | None = None,
        guard: SafetyInterlockGuard | None = None,
        cfg: LongitudinalPositioningConfig | None = None,
        step_hook: Callable[[float], None] | None = None,
    ) -> None:
        self.calib = dict(calib_data)
        self.T_C2V = np.asarray(self.calib["T_C2V"], dtype=np.float64)
        validate_se3_transform(self.T_C2V, tol=1e-6)
        if self.T_C2V[2, 3] <= 0.0:
            raise ValueError(f"Invalid calib T_C2V: camera height t_z={self.T_C2V[2, 3]:.2f} <= 0.")
        self.chassis = chassis
        self.camera = camera
        self.guard = guard
        self.cfg = cfg or LongitudinalPositioningConfig()
        self.cfg.validate()
        self.step_hook = step_hook

    def _wait_step(self, dt_s: float) -> None:
        if self.step_hook is not None:
            self.step_hook(dt_s)
        else:
            time.sleep(dt_s)

    def _resolve_corner_pixel(
        self, rgbd: AlignedRGBD, corner_rc: tuple[int, int]
    ) -> tuple[float, float] | None:
        self._last_grid: np.ndarray | None = None
        det = detect_and_reorder_chessboard_11x8(
            rgbd.color_bgr,
            cols=int(self.cfg.pattern_cols),
            rows=int(self.cfg.pattern_rows),
        )
        if det is None:
            return None
        grid, _ = det
        self._last_grid = grid
        r, c = int(corner_rc[0]), int(corner_rc[1])
        if not (0 <= r < grid.shape[0] and 0 <= c < grid.shape[1]):
            return None
        return float(grid[r, c, 0]), float(grid[r, c, 1])

    def run(
        self,
        *,
        target_dx_mm: float | None = None,
        target_corner_rc: tuple[int, int] | None = None,
        max_steps: int = 800,
        on_progress: Callable[[dict[str, Any]], None] | None = None,
        on_frame: Callable[[AlignedRGBD, tuple[float, float] | None, dict[str, Any]], None] | None = None,
        abort_check: Callable[[], bool] | None = None,
    ) -> dict[str, Any]:
        """Execute longitudinal X-only approach to selected target without lateral steering or Z motion."""
        self.cfg.validate()
        if self.guard is not None:
            self.guard.assert_chassis_move_allowed("longitudinal_target_move")

        def _emit(stage: str, **extra: Any) -> None:
            if on_progress is None:
                return
            on_progress({"stage": stage, "execution_mode": self.cfg.execution_mode, **extra})

        start_odom = self.chassis.get_odom_state()
        if not start_odom.valid:
            raise RuntimeError("Chassis odometry is invalid/stale; cannot start longitudinal move.")

        if self.cfg.execution_mode == "distance_only":
            dx_cmd: float | None = float(target_dx_mm) if target_dx_mm is not None else None
            initial_dy: float | None = None
            if dx_cmd is None:
                if self.camera is None or target_corner_rc is None:
                    raise ValueError(
                        "distance_only mode requires either target_dx_mm or (camera + target_corner_rc)."
                    )
                rgbd = self.camera.get_aligned_rgbd()
                uv = self._resolve_corner_pixel(rgbd, target_corner_rc)
                if uv is None:
                    raise RuntimeError(f"Chessboard corner {target_corner_rc} not detected in current frame.")
                est = compute_board_target_in_vehicle(
                    uv[0], uv[1], rgbd, self.calib, use_board_plane=True
                )
                if not est["valid"]:
                    raise RuntimeError(f"Cannot resolve target ray intersection: {est['reason']}")
                dx_cmd = float(est["dx_mm"])
                initial_dy = float(est["dy_mm"])
                if on_frame is not None:
                    on_frame(rgbd, uv, est)

            if not math.isfinite(dx_cmd) or abs(dx_cmd) > self.cfg.max_move_mm:
                raise ValueError(
                    f"Target X displacement {dx_cmd:.1f} mm exceeds safe limit ±{self.cfg.max_move_mm:.1f} mm."
                )

            _emit("distance_move_start", target_dx_mm=dx_cmd, initial_dy_mm=initial_dy)
            move_res = self.chassis.move_linear_distance_mm(
                dx_cmd,
                speed_mm_s=self.cfg.speed_mm_s,
                pos_tol_mm=self.cfg.pos_tol_mm,
                settle_s=self.cfg.brake_settle_s,
                use_imu_heading=self.cfg.use_imu_heading,
                abort_check=abort_check,
                on_progress=lambda p: _emit(
                    "distance_moving",
                    dx_mm=float(p["remaining_mm"]),
                    remaining_mm=float(p["remaining_mm"]),
                    traveled_mm=float(p["traveled_mm"]),
                    target_mm=float(p.get("target_mm", dx_cmd)),
                    target_dx_mm=dx_cmd,
                    cmd_vx_mm_s=float(p.get("cmd_vx_mm_s", 0.0)),
                    stale_wheels=list(p.get("stale_wheels") or ()),
                ),
            )
            odom_end = self.chassis.get_odom_state()
            odom_delta_x = (
                (odom_end.x_mm - start_odom.x_mm) * math.cos(start_odom.yaw_rad)
                + (odom_end.y_mm - start_odom.y_mm) * math.sin(start_odom.yaw_rad)
            )
            post_visual_dx: float | None = None
            post_visual_dy: float | None = initial_dy
            in_blind = False
            if self.camera is not None and target_corner_rc is not None:
                try:
                    rgbd_post = self.camera.get_aligned_rgbd()
                    uv_post = self._resolve_corner_pixel(rgbd_post, target_corner_rc)
                    if uv_post is None:
                        in_blind = True
                    else:
                        est_post = compute_board_target_in_vehicle(
                            uv_post[0], uv_post[1], rgbd_post, self.calib, use_board_plane=True
                        )
                        if est_post["valid"]:
                            post_visual_dx = float(est_post["dx_mm"])
                            post_visual_dy = float(est_post["dy_mm"])
                        if on_frame is not None:
                            on_frame(rgbd_post, uv_post, est_post)
                except Exception:
                    pass

            final_dx = (
                post_visual_dx
                if post_visual_dx is not None
                else float(dx_cmd - move_res["actual_odom_mm"])
            )
            _emit(
                "completed",
                target_dx_mm=dx_cmd,
                final_dx_mm=final_dx,
                odom_delta_x_mm=float(move_res["actual_odom_mm"]),
            )
            return {
                "status": "completed",
                "execution_mode": "distance_only",
                "initial_dx_mm": float(dx_cmd),
                "final_dx_mm": float(final_dx),
                "final_dy_mm": post_visual_dy,
                "odom_delta_x_mm": float(move_res["actual_odom_mm"]),
                "projected_odom_delta_x_mm": float(odom_delta_x),
                "elapsed_s": float(move_res.get("elapsed_s", 0.0)),
                "odom_source": str(move_res.get("odom_source") or odom_end.odom_source),
                "stale_wheels": list(move_res.get("stale_wheels") or odom_end.stale_wheels),
                "blind_zone_move": None,
                "blind_zone_completed": bool(in_blind),
                "steps": 1,
                "target_corner_rc": list(target_corner_rc) if target_corner_rc is not None else None,
                "z_axis_moved": False,
                "timestamp_iso": datetime.now(timezone.utc).isoformat(),
            }

        # visual_x_closed_loop mode
        if self.camera is None or target_corner_rc is None:
            raise ValueError(
                "visual_x_closed_loop mode requires a camera and target_corner_rc=(row, col)."
            )

        heading_ctrl: HeadingHoldController | None = None
        if self.cfg.use_imu_heading:
            base_ad = self.chassis.chassis if isinstance(self.chassis, GuardedChassisController) else self.chassis
            imu_st = base_ad.get_imu_state()
            if imu_st is not None and imu_st.valid and imu_st.fresh and imu_st.calibrated:
                heading_ctrl = HeadingHoldController(base_ad.imu_cfg)
                heading_ctrl.reset(float(imu_st.yaw_rad))

        init_dx_mm: float | None = None
        last_dy_mm: float | None = None
        latched_o_xy: tuple[float, float] | None = None
        blind_move: dict[str, Any] | None = None
        final_dx_mm = float("inf")
        arrived = False
        steps_taken = 0
        t0_loop = time.monotonic()

        try:
            for step_idx in range(int(max_steps)):
                steps_taken = step_idx + 1
                if abort_check is not None and abort_check():
                    raise RuntimeError("Longitudinal positioning aborted by emergency stop.")
                if self.guard is not None and self.guard.vision_frozen:
                    raise RuntimeError("Longitudinal positioning stopped: vision frozen by Z-axis interlock.")

                odom = self.chassis.get_odom_state()
                if not odom.valid:
                    raise RuntimeError("Chassis odometry became invalid during longitudinal tracking.")

                rgbd = self.camera.get_aligned_rgbd()
                uv = self._resolve_corner_pixel(rgbd, target_corner_rc)
                est: dict[str, Any]
                if uv is not None:
                    est = compute_board_target_in_vehicle(
                        uv[0], uv[1], rgbd, self.calib, use_board_plane=True
                    )
                    if getattr(self, "_last_grid", None) is not None:
                        est["_grid"] = self._last_grid
                else:
                    est = {"valid": False, "dx_mm": None, "dy_mm": None, "reason": "corner_not_detected"}

                if on_frame is not None:
                    on_frame(rgbd, uv, est)

                if est["valid"]:
                    dx_mm = float(est["dx_mm"])
                    dy_mm = float(est["dy_mm"])
                    last_dy_mm = dy_mm
                    final_dx_mm = dx_mm

                    if init_dx_mm is None:
                        init_dx_mm = dx_mm
                        if abs(init_dx_mm) > self.cfg.max_move_mm:
                            raise ValueError(
                                f"Target X displacement {init_dx_mm:.1f} mm exceeds safe limit "
                                f"±{self.cfg.max_move_mm:.1f} mm."
                            )
                    elif abs(init_dx_mm) > self.cfg.pos_tol_mm:
                        dir_sign = math.copysign(1.0, init_dx_mm)
                        if dir_sign * (dx_mm - init_dx_mm) > self.cfg.wrong_dir_guard_mm:
                            raise RuntimeError(
                                f"视觉监测目标不减反增（初值 {init_dx_mm:+.1f} mm → 当前 {dx_mm:+.1f} mm，"
                                "判断驱动正方向可能反了），已自动刹停！请将“方向模式”切换为“车头反向 (-Vx 朝板)”后重试。"
                            )

                    c_y = math.cos(odom.yaw_rad)
                    s_y = math.sin(odom.yaw_rad)
                    latched_o_xy = (odom.x_mm + dx_mm * c_y, odom.y_mm + dx_mm * s_y)

                    if abs(dx_mm) <= self.cfg.pos_tol_mm:
                        arrived = True
                        break

                    wz_cmd = 0.0
                    if heading_ctrl is not None:
                        base_ad = (
                            self.chassis.chassis
                            if isinstance(self.chassis, GuardedChassisController)
                            else self.chassis
                        )
                        cur_imu = base_ad.get_imu_state()
                        if cur_imu is not None:
                            wz_cmd, _ = heading_ctrl.compute_wz_rad_s(cur_imu, self.cfg.control_period_s)

                    speed_mag = min(abs(self.cfg.speed_mm_s), max(8.0, abs(dx_mm) * 0.9))
                    vx_cmd = math.copysign(speed_mag, dx_mm)
                    _emit(
                        "visual_x_approaching",
                        step=step_idx,
                        dx_mm=dx_mm,
                        dy_mm=dy_mm,
                        initial_dx_mm=float(init_dx_mm),
                        traveled_mm=float(init_dx_mm - dx_mm),
                        vx_mm_s=vx_cmd,
                        wz_rad_s=wz_cmd,
                        latched=True,
                        stale_wheels=list(odom.stale_wheels),
                    )
                    self.chassis.set_velocity_mm_s(vx_cmd, wz_cmd, duration_s=1.0)
                    self._wait_step(self.cfg.control_period_s)
                elif latched_o_xy is not None:
                    c_y = math.cos(odom.yaw_rad)
                    s_y = math.sin(odom.yaw_rad)
                    dx_rem = (latched_o_xy[0] - odom.x_mm) * c_y + (latched_o_xy[1] - odom.y_mm) * s_y
                    if abs(dx_rem) > self.cfg.max_move_mm:
                        raise RuntimeError(
                            f"Blind-zone remaining distance {dx_rem:.1f} mm exceeds limit "
                            f"{self.cfg.max_move_mm:.1f} mm."
                        )
                    if abs(dx_rem) <= self.cfg.pos_tol_mm:
                        final_dx_mm = dx_rem
                        arrived = True
                        break
                    _emit(
                        "blind_zone_x_move",
                        dx_mm=dx_rem,
                        dy_mm=last_dy_mm,
                        latched=True,
                        stale_wheels=list(odom.stale_wheels),
                    )
                    blind_move = self.chassis.move_linear_distance_mm(
                        dx_rem,
                        speed_mm_s=min(self.cfg.speed_mm_s, 20.0),
                        pos_tol_mm=min(1.5, self.cfg.pos_tol_mm * 0.75),
                        settle_s=self.cfg.brake_settle_s,
                        use_imu_heading=self.cfg.use_imu_heading,
                        abort_check=abort_check,
                    )
                    odom_after = self.chassis.get_odom_state()
                    final_dx_mm = (
                        (latched_o_xy[0] - odom_after.x_mm) * math.cos(odom_after.yaw_rad)
                        + (latched_o_xy[1] - odom_after.y_mm) * math.sin(odom_after.yaw_rad)
                    )
                    if abs(final_dx_mm) <= self.cfg.pos_tol_mm:
                        arrived = True
                        break
                else:
                    self.chassis.brake_and_lock(settle_s=0.0)
                    _emit("searching_target", step=step_idx, reason=est.get("reason"))
                    self._wait_step(self.cfg.control_period_s)
        finally:
            self.chassis.brake_and_lock(settle_s=0.0)

        odom_end = self.chassis.brake_and_lock(settle_s=self.cfg.brake_settle_s)
        if not arrived:
            raise TimeoutError(
                f"Visual longitudinal move did not converge within {max_steps} steps "
                f"(last dx={final_dx_mm:.2f} mm)."
            )
        odom_delta_x = (
            (odom_end.x_mm - start_odom.x_mm) * math.cos(start_odom.yaw_rad)
            + (odom_end.y_mm - start_odom.y_mm) * math.sin(start_odom.yaw_rad)
        )
        _emit("completed", final_dx_mm=float(final_dx_mm), odom_delta_x_mm=float(odom_delta_x))
        return {
            "status": "completed",
            "execution_mode": "visual_x_closed_loop",
            "initial_dx_mm": float(init_dx_mm) if init_dx_mm is not None else 0.0,
            "final_dx_mm": float(final_dx_mm),
            "final_dy_mm": last_dy_mm,
            "odom_delta_x_mm": float(odom_delta_x),
            "elapsed_s": float(time.monotonic() - t0_loop),
            "odom_source": str(odom_end.odom_source),
            "stale_wheels": list(odom_end.stale_wheels),
            "blind_zone_move": blind_move,
            "blind_zone_completed": bool(blind_move is not None),
            "steps": steps_taken,
            "target_corner_rc": list(target_corner_rc),
            "z_axis_moved": False,
            "timestamp_iso": datetime.now(timezone.utc).isoformat(),
        }

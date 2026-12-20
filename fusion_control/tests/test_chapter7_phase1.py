# -*- coding: utf-8 -*-
"""第 7 章整车试验软件规划第一阶段单元测试：
1. ``experiment_recorder`` 多线程同步归档与断数 ``fresh=False`` 严格标记；
2. ``vision_bridge`` 基于显式 ``request_id`` 的乱序/异常保存精确回执匹配；
3. ``rock_geometry`` ``{D}->{C}->{V}->{B}`` (-44.0 mm 偏置) 投影、凸包、高度超限与质量门控；
4. ``analysis.hidden_rock_73`` 因果特征严格无未来/无侧向力泄漏与 ``--validate-rover-csv``。
"""

from __future__ import annotations

import csv
import inspect
import json
import math
import os
import sys
import tempfile
import threading
import time
import unittest
from contextlib import redirect_stdout
from io import StringIO
from pathlib import Path
from types import SimpleNamespace

from unittest.mock import patch

import numpy as np

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

from PySide6.QtGui import QFont, QFontDatabase
from PySide6.QtWidgets import QApplication

THIS_DIR = Path(__file__).resolve().parent
FUSION_DIR = THIS_DIR.parent
ROOT_DIR = FUSION_DIR.parent
for p in (str(ROOT_DIR), str(FUSION_DIR)):
    if p not in sys.path:
        sys.path.insert(0, p)

from analysis.hidden_rock_73 import (
    DEFAULT_MODEL_OUTPUT,
    TrialCurve,
    extract_causal_features,
    load_exported_model,
    main as hidden_rock_main,
    predict_curve_from_model,
    run_loocv,
    FeatureConfig,
)
from experiment_recorder import (
    AXES_COLUMNS,
    CHASSIS_COLUMNS,
    EVENTS_COLUMNS,
    IMU_COLUMNS,
    SENSOR_COLUMNS,
    VISION_INDEX_COLUMNS,
    ExperimentRecorder,
)
from hand_eye_calibration.geometry_utils import CameraIntrinsics, intersect_ray_with_ground_plane, transform_points
from main import FusionMainWindow
from rock_geometry import (
    DEFAULT_CALIB_YAML_PATH,
    FrameQualityGate,
    assess_frame_quality,
    draw_ground_protection_circle,
    load_T_C2V,
    project_ground_circle_to_pixels,
    project_rocks_from_frame,
)
from vision_bridge import VisionBridgeController


def _read_csv_rows(path: Path) -> tuple[list[str], list[dict[str, str]]]:
    with path.open("r", encoding="utf-8", newline="") as fp:
        reader = csv.DictReader(fp)
        return list(reader.fieldnames or []), list(reader)


def _sample_sdo_monitoring(fresh: bool = True) -> dict[str, dict]:
    return {
        "A": {
            "name": "A",
            "node_id": 1,
            "fields": {
                "VELOCITY": {"value": 25.0, "valid": True, "fresh": fresh, "unsupported": False},
                "CURRENT": {"value": 0.42, "valid": True, "fresh": fresh, "unsupported": False},
                "VOLTAGE": {"value": 24.1, "valid": True, "fresh": fresh, "unsupported": False},
            },
        },
        "B": {
            "name": "B",
            "node_id": 3,
            "fields": {
                "VELOCITY": {"value": 25.0, "valid": True, "fresh": fresh, "unsupported": False},
                "CURRENT": {"value": 0.45, "valid": True, "fresh": fresh, "unsupported": False},
            },
        },
        "C": {
            "name": "C",
            "node_id": 2,
            "fields": {
                "VELOCITY": {"value": -25.0, "valid": True, "fresh": fresh, "unsupported": False},
                "CURRENT": {"value": -0.44, "valid": True, "fresh": fresh, "unsupported": False},
            },
        },
        "D": {
            "name": "D",
            "node_id": 4,
            "fields": {
                "VELOCITY": {"value": -25.0, "valid": True, "fresh": fresh, "unsupported": False},
                "CURRENT": {"value": -0.46, "valid": True, "fresh": fresh, "unsupported": False},
            },
        },
    }


class TestExperimentRecorder(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.app = QApplication.instance() or QApplication([])
        for fp in (r"C:\Windows\Fonts\msyh.ttc", r"C:\Windows\Fonts\msyhbd.ttc"):
            if os.path.isfile(fp):
                QFontDatabase.addApplicationFont(fp)
        cls.app.setFont(QFont("Microsoft YaHei UI", 9))

    def setUp(self) -> None:
        self._tmpdir = tempfile.TemporaryDirectory()
        self.base_dir = Path(self._tmpdir.name) / "trials"

    def tearDown(self) -> None:
        self._tmpdir.cleanup()

    def test_directory_layout_run_json_and_all_csv_schemas(self) -> None:
        with ExperimentRecorder(
            "batch_01",
            "run_001",
            point_idx=2,
            attempt_idx=3,
            base_dir=self.base_dir,
            group="7.3_hidden_rock",
            soil_density=1.62,
            calib_yaml="hand_eye_calibration/data/calib_mount_a.yaml",
        ) as rec:
            expected_dir = self.base_dir / "batch_01" / "run_001" / "P02" / "A03"
            self.assertEqual(rec.attempt_dir, expected_dir)
            rec.record_event("trial_start", {"note": "point 2"})
            rec.record_chassis_snapshot(
                {
                    "target": (0.025, 0.0),
                    "telemetry": {"vx_m_s": 0.024, "wz_rad_s": 0.0, "voltage_v": 24.0},
                    "motor_monitoring": _sample_sdo_monitoring(True),
                    "odom": {"x_mm": 120.5},
                }
            )
            rec.record_imu(0.0, -9.81, 0.0, 0.0, -0.02, 0.0, 0.1, -0.2, rel_yaw_deg=1.5)
            rec.record_sensor(12.34, 0.25, force_zeroed_n=12.0, torque_zeroed_nm=0.22)
            rec.record_axes(15.25, 18.0)
            rec.record_vision_index("req_1", "sample_0001", 42, True, True, "accept", "/tmp/sample_0001", "/tmp/sidecar.json")

            new_dir = rec.start_attempt(2, 4)
            self.assertEqual(new_dir, self.base_dir / "batch_01" / "run_001" / "P02" / "A04")
            rec.record_event("attempt_switched", {"attempt": 4})
            self.assertTrue(rec.flush(timeout=3.0))

        self.assertEqual(rec.errors, [])
        run_meta = json.loads((expected_dir / "run.json").read_text(encoding="utf-8"))
        self.assertEqual(run_meta["batch_id"], "batch_01")
        self.assertEqual(run_meta["run_id"], "run_001")
        self.assertEqual(run_meta["group"], "7.3_hidden_rock")
        self.assertAlmostEqual(run_meta["soil_density"], 1.62)
        self.assertAlmostEqual(run_meta["probe_offset_y_in_body_mm"], -44.0)
        self.assertAlmostEqual(run_meta["force_limit_n"], 50.0)
        self.assertAlmostEqual(run_meta["torque_limit_nm"], 2.0)
        self.assertIn("T", run_meta["wall_time_iso"])
        self.assertEqual(run_meta["counts"]["sensor"], 1)

        schema_checks = [
            ("events.csv", EVENTS_COLUMNS),
            ("chassis.csv", CHASSIS_COLUMNS),
            ("imu.csv", IMU_COLUMNS),
            ("sensor.csv", SENSOR_COLUMNS),
            ("axes.csv", AXES_COLUMNS),
            ("vision_index.csv", VISION_INDEX_COLUMNS),
        ]
        for fname, expected_cols in schema_checks:
            cols, rows = _read_csv_rows(expected_dir / fname)
            self.assertEqual(tuple(cols), expected_cols)
            self.assertEqual(len(rows), 1)

        _, ch_rows = _read_csv_rows(expected_dir / "chassis.csv")
        self.assertEqual(ch_rows[0]["velocity_source"], "sdo_velocity")
        self.assertAlmostEqual(float(ch_rows[0]["curr_D_a"]), -0.46)
        self.assertAlmostEqual(float(ch_rows[0]["spd_A_rpm"]), 25.0)
        self.assertAlmostEqual(float(ch_rows[0]["odom_x_mm"]), 120.5)

        _, a4_ev = _read_csv_rows((self.base_dir / "batch_01" / "run_001" / "P02" / "A04" / "events.csv"))
        self.assertEqual(a4_ev[0]["point_id"], "P02")
        self.assertEqual(a4_ev[0]["attempt_id"], "A04")
        self.assertEqual(json.loads(a4_ev[0]["value_json"])["attempt"], 4)

    def test_multithreaded_concurrent_writes_no_drop(self) -> None:
        rec = ExperimentRecorder("batch_mt", "run_mt", base_dir=self.base_dir)
        attempt_dir = rec.attempt_dir

        def _push_sensor() -> None:
            for k in range(120):
                rec.record_sensor(0.5 * k, 0.01 * k)

        def _push_axes() -> None:
            for k in range(80):
                rec.record_axes(0.25 * k, 0.5 * k)

        def _push_imu() -> None:
            for k in range(60):
                rec.record_imu(0.0, -9.81, 0.0, 0.0, -0.05, 0.0, 0.0, 0.0)

        def _push_chassis_and_events() -> None:
            for k in range(50):
                rec.record_chassis_snapshot({"target": (0.02, 0.0), "telemetry": {"vx_m_s": 0.02, "wz_rad_s": 0.0}})
                rec.record_event("tick", {"k": k})

        threads = [
            threading.Thread(target=_push_sensor),
            threading.Thread(target=_push_axes),
            threading.Thread(target=_push_imu),
            threading.Thread(target=_push_chassis_and_events),
        ]
        for th in threads:
            th.start()
        for th in threads:
            th.join(timeout=5.0)
        rec.close(timeout=5.0)
        self.assertEqual(rec.errors, [])

        run_meta = json.loads((attempt_dir / "run.json").read_text(encoding="utf-8"))
        self.assertEqual(run_meta["counts"]["sensor"], 120)
        self.assertEqual(run_meta["counts"]["axes"], 80)
        self.assertEqual(run_meta["counts"]["imu"], 60)
        self.assertEqual(run_meta["counts"]["chassis"], 50)
        self.assertEqual(run_meta["counts"]["events"], 50)

        _, sensor_rows = _read_csv_rows(attempt_dir / "sensor.csv")
        self.assertEqual(len(sensor_rows), 120)
        self.assertEqual({int(r["seq"]) for r in sensor_rows}, set(range(1, 121)))

    def test_axes_drop_never_marks_stale_value_fresh(self) -> None:
        with ExperimentRecorder("batch_stale", "run_stale", base_dir=self.base_dir) as rec:
            attempt_dir = rec.attempt_dir
            rec.record_axes(10.0, 20.0)
            rec.record_axes(None, 25.0)
            # 即使调用方误传 pen_fresh=True，pen_mm=None 也必须强制写 False
            rec.record_axes(None, None, pen_fresh=True, cut_fresh=True)
            rec.record_axes(10.0, 20.0, pen_fresh=False, cut_fresh=False)

        _, rows = _read_csv_rows(attempt_dir / "axes.csv")
        self.assertEqual(len(rows), 4)
        self.assertEqual((rows[0]["pen_fresh"], rows[0]["cut_fresh"]), ("True", "True"))
        self.assertEqual((rows[1]["pen_mm"], rows[1]["pen_fresh"], rows[1]["cut_fresh"]), ("", "False", "True"))
        self.assertEqual((rows[2]["pen_mm"], rows[2]["pen_fresh"], rows[2]["cut_deg"], rows[2]["cut_fresh"]), ("", "False", "", "False"))
        self.assertEqual((rows[3]["pen_fresh"], rows[3]["cut_fresh"]), ("False", "False"))

    def test_app_controller_recorder_integration_and_stale_encoder_guard(self) -> None:
        ini_path = Path(self._tmpdir.name) / "test.ini"
        with patch("main.serial.tools.list_ports.comports", return_value=[]):
            win = FusionMainWindow(settings_path=str(ini_path))
        ctrl = win.controller
        try:
            rec = ctrl.start_experiment_recording("batch_gui", "run_gui", base_dir=self.base_dir, group="7.2")
            attempt_dir = rec.attempt_dir

            ctrl._on_chassis_update(
                {
                    "target": (0.03, 0.0),
                    "telemetry": {
                        "vx_m_s": 0.03,
                        "vy_m_s": 0.0,
                        "wz_rad_s": 0.0,
                        "voltage_v": 24.3,
                        "flag_stop": 0,
                        "accel_raw": (0, 0, 0),
                        "gyro_raw": (0, 0, 0),
                    },
                    "motor_monitoring": _sample_sdo_monitoring(True),
                    "odom": {"x_mm": 88.0},
                }
            )
            ctrl._on_imu_ready(
                {
                    "accel": (0.0, -9.81, 0.0),
                    "gyro": (0.0, -0.05, 0.0),
                    "pitch_deg": 0.2,
                    "roll_deg": -0.1,
                    "rel_yaw_deg": 2.34,
                }
            )
            ctrl._on_encoders_ready(14.5, 36.0)
            # 模拟贯入编码器断数（pen_mm=None），绝不能把旧缓存 14.5 标为 pen_fresh=True
            ctrl._on_encoders_ready(None, 37.5)
            ctrl._on_sensor_data_ready(18.5, 0.45)
            ctrl.protection.observe(54.0, 0.45)
            ctrl.global_emergency_stop()

            self.assertTrue(ctrl.request_shutdown())
            self.assertTrue(rec.is_closed)

            _, ax_rows = _read_csv_rows(attempt_dir / "axes.csv")
            self.assertEqual(len(ax_rows), 2)
            self.assertEqual((ax_rows[0]["pen_mm"], ax_rows[0]["pen_fresh"]), ("14.5", "True"))
            self.assertEqual((ax_rows[1]["pen_mm"], ax_rows[1]["pen_fresh"], ax_rows[1]["cut_fresh"]), ("", "False", "True"))

            _, ev_rows = _read_csv_rows(attempt_dir / "events.csv")
            ev_types = [r["event_type"] for r in ev_rows]
            self.assertIn("overload_tripped", ev_types)
            self.assertIn("global_emergency_stop", ev_types)
        finally:
            ctrl.stop_experiment_recording()
            win.close()
            win.deleteLater()
            self.app.processEvents()


class TestVisionBridgeRequestId(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.app = QApplication.instance() or QApplication([])

    def _pump(self, predicate, timeout: float = 2.0) -> None:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self.app.processEvents()
            if predicate():
                return
            time.sleep(0.01)
        self.fail("Timeout waiting for Qt condition")

    def test_out_of_order_save_and_partial_error_match_exact_request_id(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            out_root = Path(tmp) / "vision"
            trials_root = Path(tmp) / "trials"

            class _FakeSession:
                def __init__(self, config: dict) -> None:
                    self.config = dict(config)
                    self.events = __import__("queue").SimpleQueue()
                    self.closed = threading.Event()
                    self.camera = None
                    self.camera_config = {}
                    self.model_info = {}
                    self.error = None
                    self.frame = SimpleNamespace(
                        sequence=10,
                        rgb=np.zeros((32, 32, 3), dtype=np.uint8),
                        depth=np.zeros((32, 32), dtype=np.uint16),
                        overlay=np.zeros((32, 32, 3), dtype=np.uint8),
                        masks=np.zeros((0, 32, 32), dtype=bool),
                        instances=[],
                        reference={"rms_mm": 1.1, "inlier_fraction": 0.9},
                        pair_info={"status": "ok", "depth_minus_rgb_ms": 0.5},
                        arrival=time.perf_counter(),
                        finished=time.perf_counter(),
                    )

                def start(self) -> None:
                    pass

                def stop(self) -> None:
                    self.closed.set()

                def read(self):
                    return self.frame

                def statistics(self, seconds: int = 2) -> dict:
                    return {}

            class _ManualWriter:
                def __init__(self, events) -> None:
                    self.events = events
                    self.closed = threading.Event()
                    self.held: list[tuple[str, str]] = []

                def submit(self, root, frame, camera_config, model_info, config) -> None:
                    idx = len(self.held) + 1
                    sample_dir = Path(root) / "samples" / f"sample_{idx:04d}"
                    sample_dir.mkdir(parents=True, exist_ok=True)
                    (sample_dir / "metadata.json").write_text(
                        json.dumps({"settings": {"save_request_id": config["save_request_id"]}}),
                        encoding="utf-8",
                    )
                    self.held.append((config["save_request_id"], str(sample_dir)))

                def emit_saved(self, idx: int) -> None:
                    self.events.put(("saved", self.held[idx][1]))

                def emit_error(self, idx: int, msg: str) -> None:
                    self.events.put(("save_error", {"request_id": self.held[idx][0], "error": msg}))

                def close(self) -> None:
                    self.closed.set()

            sessions: list[_FakeSession] = []
            writers: list[_ManualWriter] = []
            vc = VisionBridgeController(
                session_factory=lambda cfg: sessions.append(_FakeSession(cfg)) or sessions[-1],
                writer_factory=lambda ev: writers.append(_ManualWriter(ev)) or writers[-1],
            )
            receipts: list[dict] = []
            with ExperimentRecorder("b_vis", "r_vis", base_dir=trials_root) as rec:
                vc.sample_save_completed.connect(
                    lambda d: (
                        receipts.append(d),
                        rec.record_vision_index(
                            d["request_id"],
                            d["sample_id"],
                            d["sequence"],
                            d["pair_ok"],
                            d["ref_ok"],
                            d["decision"],
                            d["sample_dir"],
                            d["sidecar_path"],
                        )
                        if d.get("status") == "saved"
                        else None,
                    )
                )
                vc.start_recognition({"output": str(out_root), "model": "dummy.pt"})
                sess = sessions[0]
                wr = writers[0]

                # 提交 req_1 (seq=10, force=11.1) 与 req_2 (seq=20, force=22.2) 与 req_3 (seq=30, force=33.3)
                sess.frame.sequence = 10
                self.assertTrue(vc.save_current_group(str(out_root), rover_context={"sensor": {"force_n": 11.1}}, request_id="req_1", decision="recapture"))
                sess.frame.sequence = 20
                sess.frame.finished = time.perf_counter()
                self.assertTrue(vc.save_current_group(str(out_root), rover_context={"sensor": {"force_n": 22.2}}, request_id="req_2", decision="accept"))
                sess.frame.sequence = 30
                sess.frame.finished = time.perf_counter()
                self.assertTrue(vc.save_current_group(str(out_root), rover_context={"sensor": {"force_n": 33.3}}, request_id="req_3", decision="accept"))

                # 先让 req_2 写完（乱序返回），req_1 报错，再让 req_3 写完
                wr.emit_saved(1)
                wr.emit_error(0, "disk error")
                wr.emit_saved(2)
                self._pump(lambda: len(receipts) == 3)
                rec.flush()

                s2 = json.loads((out_root / "rover_snapshots" / "sample_0002_rover_context.json").read_text(encoding="utf-8"))
                s3 = json.loads((out_root / "rover_snapshots" / "sample_0003_rover_context.json").read_text(encoding="utf-8"))
                self.assertEqual(s2["request_id"], "req_2")
                self.assertEqual(s2["sequence"], 20)
                self.assertAlmostEqual(s2["rover_context"]["sensor"]["force_n"], 22.2)
                self.assertEqual(s3["request_id"], "req_3")
                self.assertEqual(s3["sequence"], 30)
                self.assertAlmostEqual(s3["rover_context"]["sensor"]["force_n"], 33.3)
                self.assertFalse((out_root / "rover_snapshots" / "sample_0001_rover_context.json").exists())

                _, v_rows = _read_csv_rows(rec.attempt_dir / "vision_index.csv")
                self.assertEqual([r["request_id"] for r in v_rows], ["req_2", "req_3"])
                self.assertEqual([r["decision"] for r in v_rows], ["accept", "accept"])
            vc.request_shutdown()
            self._pump(lambda: not vc.is_busy())


class TestRockGeometry(unittest.TestCase):
    def _make_calibration_and_intrinsics(self) -> tuple[dict, np.ndarray, np.ndarray, CameraIntrinsics]:
        theta = math.radians(5.0)
        # depth -> rgb 旋转（列主序导出检验）+ 59 mm 基线平移
        R_d2c = np.array(
            [
                [math.cos(theta), 0.0, math.sin(theta)],
                [0.0, 1.0, 0.0],
                [-math.sin(theta), 0.0, math.cos(theta)],
            ],
            dtype=np.float64,
        )
        t_d2c_m = np.array([0.059, -0.002, 0.001], dtype=np.float64)
        w, h = 640, 480
        fx, fy, cx, cy = 520.0, 520.0, 320.0, 240.0
        calib = {
            "profiles": {
                "rgb": {
                    "width": w,
                    "height": h,
                    "intrinsics": {
                        "fx": fx,
                        "fy": fy,
                        "ppx": cx,
                        "ppy": cy,
                        "distortion_model": "BrownConrady",
                        "coefficients": [0.0, 0.0, 0.0, 0.0, 0.0],
                    },
                }
            },
            "extrinsics": {
                "depth_to_rgb": {
                    "rotation": R_d2c.reshape(-1, order="F").tolist(),
                    "translation_m": t_d2c_m.tolist(),
                    "rotation_layout": "column-major",
                }
            },
            "depth_scale": 0.001,
        }
        intr = CameraIntrinsics(width=w, height=h, fx=fx, fy=fy, cx=cx, cy=cy)
        return calib, R_d2c, t_d2c_m, intr

    def _v_mm_to_d_m(self, pts_v_mm: np.ndarray, T_C2V: np.ndarray, R_d2c: np.ndarray, t_d2c_m: np.ndarray) -> np.ndarray:
        T_V2C = np.linalg.inv(T_C2V)
        pts_c_mm = transform_points(T_V2C, pts_v_mm)
        pts_c_m = pts_c_mm / 1000.0
        return (pts_c_m - t_d2c_m) @ R_d2c  # R_d2c.T.T = R_d2c^{-1}

    def test_transform_chain_c_v_b_hulls_and_height_over_limit(self) -> None:
        T_C2V = load_T_C2V(DEFAULT_CALIB_YAML_PATH)
        calib, R_d2c, t_d2c_m, _ = self._make_calibration_and_intrinsics()

        # Rock 1: height 80.0 mm (< 140 mm); Rock 2: height 155.0 mm (>= 140 mm)
        rock1_v = np.array(
            [
                [320.0, -20.0, 0.0],
                [380.0, -20.0, 0.0],
                [380.0, 30.0, 0.0],
                [320.0, 30.0, 0.0],
                [350.0, 5.0, 80.0],
                # 以下两条分别为不可见与无效点，应被严格剔除
                [350.0, 5.0, 300.0],
                [350.0, 5.0, 400.0],
            ],
            dtype=np.float64,
        )
        rock2_v = np.array(
            [
                [420.0, 40.0, 0.0],
                [480.0, 40.0, 0.0],
                [450.0, 90.0, 155.0],
            ],
            dtype=np.float64,
        )
        all_v = np.vstack([rock1_v, rock2_v])
        pts_d_m = self._v_mm_to_d_m(all_v, T_C2V, R_d2c, t_d2c_m)

        labels = np.array([1, 1, 1, 1, 1, 1, 1, 2, 2, 2], dtype=np.uint16)
        visible = np.array([True, True, True, True, True, False, True, True, True, True], dtype=bool)
        valid = np.array([True, True, True, True, True, True, False, True, True, True], dtype=bool)

        masks = np.zeros((2, 480, 640), dtype=bool)
        masks[0, 100:150, 200:250] = True
        masks[1, 160:220, 280:330] = True

        frame = SimpleNamespace(
            rgb=np.zeros((480, 640, 3), dtype=np.uint8),
            masks=masks,
            instances=[
                {"display_id": 1, "class_name": "rock", "confidence": 0.91, "depth_coverage_percent": 82.0},
                {"display_id": 2, "class_name": "rock", "confidence": 0.88, "depth_coverage_percent": 79.0},
            ],
            geometry=SimpleNamespace(xyz=pts_d_m, labels=labels, visible=visible, valid=valid),
            calibration=calib,
            reference={"rms_mm": 1.2, "inlier_fraction": 0.85},
            pair_info={"status": "ok"},
        )

        rocks = project_rocks_from_frame(frame, T_C2V, use_reference_plane=False)
        self.assertEqual(len(rocks), 2)
        r1, r2 = rocks
        self.assertEqual(r1.point_count, 5)
        np.testing.assert_allclose(r1.points_v_mm, rock1_v[:5], atol=1e-4)
        np.testing.assert_allclose(r1.points_b_mm[:, 0], r1.points_v_mm[:, 0], atol=1e-6)
        np.testing.assert_allclose(r1.points_b_mm[:, 1], r1.points_v_mm[:, 1] - 44.0, atol=1e-6)
        np.testing.assert_allclose(r1.hull_b_xy[:, 1], r1.hull_v_xy[:, 1] - 44.0, atol=1e-6)
        self.assertEqual(len(r1.hull_v_xy), 4)
        self.assertAlmostEqual(r1.height_mm, 80.0, places=4)
        self.assertFalse(r1.height_over_limit)

        self.assertAlmostEqual(r2.height_mm, 155.0, places=4)
        self.assertTrue(r2.height_over_limit)

    def test_project_ground_circle_to_pixels_roundtrip(self) -> None:
        T_C2V = load_T_C2V(DEFAULT_CALIB_YAML_PATH)
        _, _, _, intr = self._make_calibration_and_intrinsics()
        cx_v, cy_v, radius = 380.0, -44.0, 60.0

        uv = project_ground_circle_to_pixels((cx_v, cy_v), radius, T_C2V, intr, num_samples=36)
        self.assertEqual(uv.shape, (36, 2))

        recovered = []
        for u, v in uv:
            res = intersect_ray_with_ground_plane(float(u), float(v), intr, T_C2V)
            self.assertTrue(res["valid"])
            recovered.append(res["pt_v_mm"])
        rec_arr = np.asarray(recovered)
        np.testing.assert_allclose(np.mean(rec_arr[:, :2], axis=0), [cx_v, cy_v], atol=1e-3)
        radii = np.hypot(rec_arr[:, 0] - cx_v, rec_arr[:, 1] - cy_v)
        np.testing.assert_allclose(radii, radius, atol=1e-3)

        canvas, drawn_uv = draw_ground_protection_circle(
            np.zeros((480, 640, 3), dtype=np.uint8), (cx_v, cy_v), radius, T_C2V, intr
        )
        self.assertEqual(len(drawn_uv), 72)
        self.assertGreater(int(np.sum(canvas > 0)), 0)

    def test_assess_frame_quality_gates_and_first_frame_retention(self) -> None:
        T_C2V = load_T_C2V(DEFAULT_CALIB_YAML_PATH)
        calib, _, _, intr = self._make_calibration_and_intrinsics()
        h, w = 480, 640

        def _make_frame(*, pair_status="ok", reference=None, touch_edge=False, zero_target_depth=False):
            if reference is None:
                reference = {"rms_mm": 1.2, "inlier_fraction": 0.85}
            masks = np.zeros((1, h, w), dtype=bool)
            if touch_edge:
                masks[0, 0:40, 100:150] = True
            else:
                masks[0, 100:160, 180:260] = True
            depth_mm = np.full((h, w), 650.0, dtype=np.float32)
            if zero_target_depth:
                # 将候选落点保护圆反投影区域内绝大部分深度置零
                uv = project_ground_circle_to_pixels((380.0, 0.0), 80.0, T_C2V, intr)
                import cv2
                hole_mask = np.zeros((h, w), dtype=np.uint8)
                cv2.fillPoly(hole_mask, [np.round(uv).astype(np.int32).reshape(-1, 1, 2)], 1)
                depth_mm[hole_mask > 0] = 0.0
            return SimpleNamespace(
                rgb=np.zeros((h, w, 3), dtype=np.uint8),
                depth_mm=depth_mm,
                masks=masks,
                instances=[{"display_id": 1, "depth_coverage_percent": 82.0, "dimension_status": "ok"}],
                calibration=calib,
                reference=reference,
                pair_info={"status": pair_status},
            )

        f1_bad_pair = _make_frame(pair_status="pair_too_far")
        f2_bad_edge = _make_frame(touch_edge=True)
        f3_good = _make_frame()
        gate = FrameQualityGate()

        q1 = gate.evaluate(f1_bad_pair, target_v_xy=(380.0, 0.0), T_C2V=T_C2V)
        self.assertFalse(q1.ok)
        self.assertEqual(q1.decision, "recapture")
        self.assertTrue(any("pair_status_not_ok" in r for r in q1.reasons))
        self.assertIs(q1.retained_first_frame, f1_bad_pair)

        q2 = gate.evaluate(f2_bad_edge, target_v_xy=(380.0, 0.0), T_C2V=T_C2V)
        self.assertFalse(q2.ok)
        self.assertTrue(any("rock_truncated_at_edge" in r for r in q2.reasons))
        self.assertIs(q2.retained_first_frame, f1_bad_pair)

        q_no_ref = assess_frame_quality(SimpleNamespace(rgb=np.zeros((h, w, 3), dtype=np.uint8), depth_mm=np.full((h, w), 650.0), masks=np.zeros((0, h, w), dtype=bool), instances=[], calibration=calib, reference=None, pair_info={"status": "ok"}))
        self.assertFalse(q_no_ref.ok)
        self.assertIn("reference_plane_missing", q_no_ref.reasons)

        q_cov = assess_frame_quality(_make_frame(zero_target_depth=True), target_v_xy=(380.0, 0.0), T_C2V=T_C2V)
        self.assertFalse(q_cov.ok)
        self.assertTrue(any("candidate_depth_coverage_low" in r for r in q_cov.reasons))

        q3 = gate.evaluate(f3_good, target_v_xy=(380.0, 0.0), T_C2V=T_C2V)
        self.assertTrue(q3.ok)
        self.assertEqual(q3.decision, "accept")
        self.assertEqual(q3.reasons, [])
        self.assertIs(q3.retained_first_frame, f1_bad_pair)


class TestHiddenRock73(unittest.TestCase):
    def test_axial_only_signature_and_exported_model_schema(self) -> None:
        params = list(inspect.signature(extract_causal_features).parameters.keys())
        self.assertEqual(params[:4], ["z_mm", "force_n", "t_s", "envelope"])
        for forbidden in ("fx", "fy", "flat", "f_lat", "torque", "tx", "ty", "moment"):
            self.assertNotIn(forbidden, params)

        model = load_exported_model(DEFAULT_MODEL_OUTPUT)
        self.assertEqual(model["allowed_input_channels"], ["z_mm", "force_n", "t_s"])
        self.assertEqual(model["feature_names"], ["rel_dev", "excess_n", "df_dz", "sustain_steps"])
        self.assertEqual(len(model["weights"]), 4)
        self.assertEqual(model["loocv_summary"]["logreg"]["false_positives"], 0)
        self.assertEqual(model["loocv_summary"]["logreg"]["false_negatives"], 0)

    def test_strict_causality_future_perturbation_invariant(self) -> None:
        model = load_exported_model(DEFAULT_MODEL_OUTPUT)
        z = np.linspace(0.0, 90.0, 451)
        t = z / 3.0
        env = model["baseline_envelope"]
        f_base = np.interp(z, env["z_grid_mm"], env["mean_n"])
        f_perturbed = f_base.copy()
        f_perturbed[z > 40.0] += 500.0

        pred1 = predict_curve_from_model(z, f_base, t, model)
        pred2 = predict_curve_from_model(z, f_perturbed, t, model)

        mask = pred1["z_grid_mm"] <= 40.0
        np.testing.assert_array_equal(pred1["features"][mask], pred2["features"][mask])
        np.testing.assert_array_equal(pred1["probabilities"][mask], pred2["probabilities"][mask])
        self.assertFalse(pred1["alarm_triggered"])
        self.assertTrue(pred2["alarm_triggered"])
        self.assertGreater(pred2["alarm_depth_mm"], 40.0)

    def test_zero_leakage_loocv_excludes_heldout_baseline(self) -> None:
        z = np.linspace(0.0, 100.0, 201)
        t = z / 3.0
        f_clean = 0.0035 * (z ** 2)
        f_elevated_base = f_clean + np.where(z >= 35.0, 35.0, 0.0)
        f_rock = f_clean + np.where(z >= 25.0, 0.8 * (z - 25.0), 0.0)

        trials = [
            TrialCurve("b0_elevated", "基准", True, z, f_elevated_base, t, "b0", aux_f_lat_n=np.zeros_like(z)),
            TrialCurve("b1", "基准", True, z, f_clean, t, "b1", aux_f_lat_n=np.zeros_like(z)),
            TrialCurve("b2", "基准", True, z, f_clean + 0.2, t, "b2", aux_f_lat_n=np.zeros_like(z)),
            TrialCurve("r1", "石块", False, z, f_rock, t, "r1", aux_f_lat_n=np.where(z >= 27.0, 12.0, 0.0)),
            TrialCurve("r2", "石块", False, z, f_rock * 1.1, t, "r2", aux_f_lat_n=np.where(z >= 27.0, 15.0, 0.0)),
            TrialCurve("r3", "石块", False, z, f_rock * 0.9, t, "r3", aux_f_lat_n=np.where(z >= 27.0, 10.0, 0.0)),
        ]
        res = run_loocv(trials, cfg=FeatureConfig(prob_threshold=0.80, confirm_steps=2))
        b0_row = [r for r in res["per_trial"] if r["trial_id"] == "b0_elevated"][0]
        # 若发生基线泄漏，b0 会进自身训练包络导致漏判无超额；无泄漏则 b0 会对 b1/b2 的包络产生高概率响应
        self.assertTrue(b0_row["logreg_alarm"])
        self.assertEqual(res["logreg"]["false_negatives"], 0)

    def test_validate_rover_csv_cli_standalone_and_recorder_dir(self) -> None:
        model = load_exported_model(DEFAULT_MODEL_OUTPUT)
        env = model["baseline_envelope"]
        with tempfile.TemporaryDirectory() as tmp:
            tmp_dir = Path(tmp)
            csv_path = tmp_dir / "rover_rock_free.csv"
            z = np.linspace(0.0, 95.0, 191)
            f = np.interp(z, env["z_grid_mm"], env["mean_n"])
            t = z / 3.0
            with csv_path.open("w", encoding="utf-8", newline="") as fp:
                wr = csv.writer(fp)
                wr.writerow(["z_mm", "force_n", "t_s"])
                for zi, fi, ti in zip(z, f, t):
                    wr.writerow([f"{zi:.3f}", f"{fi:.4f}", f"{ti:.4f}"])

            trials_root = tmp_dir / "trials"
            with ExperimentRecorder("b_val", "r_val", base_dir=trials_root) as rec:
                attempt_dir = rec.attempt_dir
                t0 = time.monotonic_ns()
                for idx, (zi, fi) in enumerate(zip(z[:100], f[:100])):
                    ts = t0 + idx * 100_000_000
                    rec.record_axes(float(zi), 0.0, pen_fresh=True, cut_fresh=True, t_mono_ns=ts)
                    rec.record_sensor(float(fi), 0.0, force_zeroed_n=float(fi), torque_zeroed_nm=0.0, t_mono_ns=ts)
                # 尾部注入断数状态（pen_fresh=False）配高力干扰，验证校验入口严格剔除过期编码器行
                for k in range(5):
                    ts = t0 + (100 + k) * 100_000_000
                    rec.record_axes(None, 0.0, pen_fresh=False, cut_fresh=True, t_mono_ns=ts)
                    rec.record_sensor(65.0, 0.0, force_zeroed_n=65.0, torque_zeroed_nm=0.0, t_mono_ns=ts)

            buf = StringIO()
            with redirect_stdout(buf):
                rc = hidden_rock_main(
                    [
                        "--model",
                        str(DEFAULT_MODEL_OUTPUT),
                        "--validate-rover-csv",
                        str(csv_path),
                        "--validate-rover-csv",
                        str(attempt_dir),
                    ]
                )
            self.assertEqual(rc, 0)
            out = json.loads(buf.getvalue())
            self.assertEqual(len(out["results"]), 2)
            for item in out["results"]:
                self.assertFalse(item["alarm_triggered"])
                self.assertEqual(item["verdict"], "clean_no_false_alarm")


if __name__ == "__main__":
    unittest.main()

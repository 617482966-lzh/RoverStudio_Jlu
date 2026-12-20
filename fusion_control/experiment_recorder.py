# -*- coding: utf-8 -*-
"""第 7 章整车试验多源同步记录与统一归档器。

设计约束：
1. 目录布局固定为 ``captures/trials/<batch_id>/<run_id>/P<point_idx:02d>/A<attempt_idx:02d>/``；
2. 全通道统一采用宿主单调时钟 ``time.monotonic_ns()``（仅在 ``run.json`` 额外记录启动 ``wall_time_iso``）；
3. 所有 ``record_*()`` 调用仅向无锁 ``queue.SimpleQueue`` 投递元组，绝不在 50 Hz 传感器 /
   过载保护线程、串口线程或 Qt 主线程中执行任何磁盘 I/O；
4. 机构编码器 ``axes.csv`` 在断数或超退避期严禁将缓存旧值标记为 ``fresh=True``。
"""

from __future__ import annotations

import csv
import itertools
import json
import math
import os
import queue
import re
import sys
import threading
import time
from dataclasses import asdict, dataclass, field
from datetime import datetime
from pathlib import Path
from typing import Any, Callable

try:
    from can_sdo_feedback import resolve_chassis_velocity
except ImportError:
    _PROJ_ROOT = str(Path(__file__).resolve().parent.parent)
    if _PROJ_ROOT not in sys.path:
        sys.path.insert(0, _PROJ_ROOT)
    from can_sdo_feedback import resolve_chassis_velocity


PROJECT_ROOT = Path(__file__).resolve().parent.parent
DEFAULT_TRIALS_ROOT = PROJECT_ROOT / "captures" / "trials"
DEFAULT_PROBE_OFFSET_Y_IN_BODY_MM = -44.0

EVENTS_COLUMNS = ("t_mono_ns", "point_id", "attempt_id", "event_type", "value_json")
CHASSIS_COLUMNS = (
    "t_mono_ns",
    "cmd_vx_mm_s",
    "cmd_wz_rad_s",
    "fb_vx_mm_s",
    "fb_wz_rad_s",
    "velocity_source",
    "stale_wheels",
    "odom_x_mm",
    "curr_A_a",
    "curr_B_a",
    "curr_C_a",
    "curr_D_a",
    "spd_A_rpm",
    "spd_B_rpm",
    "spd_C_rpm",
    "spd_D_rpm",
    "bus_v",
)
IMU_COLUMNS = (
    "t_mono_ns",
    "ax",
    "ay",
    "az",
    "gx",
    "gy",
    "gz",
    "pitch_deg",
    "roll_deg",
    "rel_yaw_deg",
    "valid",
)
SENSOR_COLUMNS = (
    "t_mono_ns",
    "seq",
    "force_n",
    "torque_nm",
    "force_zeroed_n",
    "torque_zeroed_nm",
    "overload_tripped",
    "valid",
)
AXES_COLUMNS = ("t_mono_ns", "pen_mm", "pen_fresh", "cut_deg", "cut_fresh")
VISION_INDEX_COLUMNS = (
    "request_id",
    "sample_id",
    "sequence",
    "pair_ok",
    "ref_ok",
    "decision",
    "sample_dir",
    "sidecar_path",
)

STREAM_HEADERS: dict[str, tuple[str, ...]] = {
    "events": EVENTS_COLUMNS,
    "chassis": CHASSIS_COLUMNS,
    "imu": IMU_COLUMNS,
    "sensor": SENSOR_COLUMNS,
    "axes": AXES_COLUMNS,
    "vision_index": VISION_INDEX_COLUMNS,
}


def _sanitize_token(raw: str, label: str) -> str:
    text = str(raw or "").strip()
    if not text or text in {".", ".."}:
        raise ValueError(f"{label} 不能为空或相对路径标记，收到: {raw!r}")
    cleaned = re.sub(r'[<>:"/\\|?*\x00-\x1f]+', "_", text)
    if not cleaned or cleaned in {".", ".."}:
        raise ValueError(f"{label} 清洗后无效: {raw!r}")
    return cleaned


def _format_float(value: Any) -> str:
    if value is None or isinstance(value, bool):
        return ""
    try:
        num = float(value)
    except (TypeError, ValueError):
        return ""
    if not math.isfinite(num):
        return ""
    text = f"{num:.6f}".rstrip("0").rstrip(".")
    if text in {"", "-0"}:
        return "0"
    return text


def _finite_float_or_none(value: Any) -> float | None:
    if value is None or isinstance(value, bool):
        return None
    try:
        num = float(value)
    except (TypeError, ValueError):
        return None
    return num if math.isfinite(num) else None


def _extract_fresh_sdo_field(
    motor_monitoring: dict[str, Any] | None,
    wheel_name: str,
    field_name: str,
) -> float | None:
    if not isinstance(motor_monitoring, dict):
        return None
    row = motor_monitoring.get(wheel_name)
    if not isinstance(row, dict):
        return None
    fields = row.get("fields")
    if not isinstance(fields, dict):
        return None
    item = fields.get(field_name)
    if not isinstance(item, dict):
        return None
    if not bool(item.get("valid")) or not bool(item.get("fresh")) or bool(item.get("unsupported")):
        return None
    return _finite_float_or_none(item.get("value"))


def _write_json_atomic(path: Path, payload: dict[str, Any]) -> None:
    tmp_path = path.with_suffix(".json.tmp")
    tmp_path.write_text(
        json.dumps(payload, ensure_ascii=False, indent=2),
        encoding="utf-8",
    )
    os.replace(tmp_path, path)


@dataclass
class TrialRunConfig:
    """单次试验归档配置。"""

    batch_id: str
    run_id: str
    point_idx: int = 1
    attempt_idx: int = 1
    base_dir: str | Path = DEFAULT_TRIALS_ROOT
    group: str = ""
    soil_density: str | float | None = None
    calib_yaml: str = ""
    probe_offset_y_in_body_mm: float = DEFAULT_PROBE_OFFSET_Y_IN_BODY_MM
    force_limit_n: float = 50.0
    torque_limit_nm: float = 2.0
    extra_meta: dict[str, Any] = field(default_factory=dict)

    def __post_init__(self) -> None:
        self.batch_id = _sanitize_token(self.batch_id, "batch_id")
        self.run_id = _sanitize_token(self.run_id, "run_id")
        self.point_idx = int(self.point_idx)
        self.attempt_idx = int(self.attempt_idx)
        if self.point_idx < 1 or self.attempt_idx < 1:
            raise ValueError(
                f"point_idx 与 attempt_idx 必须 >= 1，收到 P={self.point_idx}, A={self.attempt_idx}"
            )
        self.base_dir = Path(self.base_dir)
        self.probe_offset_y_in_body_mm = float(self.probe_offset_y_in_body_mm)
        self.force_limit_n = float(self.force_limit_n)
        self.torque_limit_nm = float(self.torque_limit_nm)
        self.extra_meta = dict(self.extra_meta or {})

    @property
    def point_id(self) -> str:
        return f"P{self.point_idx:02d}"

    @property
    def attempt_id(self) -> str:
        return f"A{self.attempt_idx:02d}"

    @property
    def attempt_dir(self) -> Path:
        return self.base_dir / self.batch_id / self.run_id / self.point_id / self.attempt_id


class ExperimentRecorder:
    """多源试验数据无阻塞异步归档器。"""

    def __init__(
        self,
        batch_id: str,
        run_id: str,
        *,
        point_idx: int = 1,
        attempt_idx: int = 1,
        base_dir: str | Path = DEFAULT_TRIALS_ROOT,
        group: str = "",
        soil_density: str | float | None = None,
        calib_yaml: str = "",
        probe_offset_y_in_body_mm: float = DEFAULT_PROBE_OFFSET_Y_IN_BODY_MM,
        force_limit_n: float = 50.0,
        torque_limit_nm: float = 2.0,
        extra_meta: dict[str, Any] | None = None,
        clock_ns: Callable[[], int] | None = None,
        flush_interval_s: float = 0.20,
    ) -> None:
        self._config = TrialRunConfig(
            batch_id=batch_id,
            run_id=run_id,
            point_idx=point_idx,
            attempt_idx=attempt_idx,
            base_dir=base_dir,
            group=group,
            soil_density=soil_density,
            calib_yaml=calib_yaml,
            probe_offset_y_in_body_mm=probe_offset_y_in_body_mm,
            force_limit_n=force_limit_n,
            torque_limit_nm=torque_limit_nm,
            extra_meta=dict(extra_meta or {}),
        )
        self._clock_ns: Callable[[], int] = clock_ns or time.monotonic_ns
        self._flush_interval_s = max(0.02, float(flush_interval_s))
        self._queue: queue.SimpleQueue = queue.SimpleQueue()
        self._sensor_seq = itertools.count(1)
        self._state_lock = threading.Lock()
        self._closed = False
        self._errors: list[str] = []

        self._point_idx = self._config.point_idx
        self._attempt_idx = self._config.attempt_idx

        start_mono_ns = int(self._clock_ns())
        wall_iso = datetime.now().astimezone().isoformat(timespec="milliseconds")
        self._queue.put(("open_attempt", self._point_idx, self._attempt_idx, start_mono_ns, wall_iso))

        self._thread = threading.Thread(
            target=self._writer_loop,
            name=f"trial-recorder-{self._config.batch_id}-{self._config.run_id}",
            daemon=True,
        )
        self._thread.start()

    @property
    def config(self) -> TrialRunConfig:
        return self._config

    @property
    def is_closed(self) -> bool:
        with self._state_lock:
            return self._closed

    @property
    def point_id(self) -> str:
        with self._state_lock:
            return f"P{self._point_idx:02d}"

    @property
    def attempt_id(self) -> str:
        with self._state_lock:
            return f"A{self._attempt_idx:02d}"

    @property
    def attempt_dir(self) -> Path:
        with self._state_lock:
            return (
                self._config.base_dir
                / self._config.batch_id
                / self._config.run_id
                / f"P{self._point_idx:02d}"
                / f"A{self._attempt_idx:02d}"
            )

    @property
    def errors(self) -> list[str]:
        with self._state_lock:
            return list(self._errors)

    def _enqueue(self, item: tuple) -> bool:
        with self._state_lock:
            if self._closed:
                return False
            self._queue.put(item)
            return True

    def start_attempt(self, point_idx: int, attempt_idx: int) -> Path:
        """切换至新的试次目录 ``P<point_idx:02d>/A<attempt_idx:02d>/`` 并打开对应文件。"""
        p_idx = int(point_idx)
        a_idx = int(attempt_idx)
        if p_idx < 1 or a_idx < 1:
            raise ValueError(f"point_idx 与 attempt_idx 必须 >= 1，收到 P={p_idx}, A={a_idx}")
        mono_ns = int(self._clock_ns())
        wall_iso = datetime.now().astimezone().isoformat(timespec="milliseconds")
        with self._state_lock:
            if self._closed:
                raise RuntimeError("ExperimentRecorder 已关闭，无法切换试次。")
            self._point_idx = p_idx
            self._attempt_idx = a_idx
            self._queue.put(("open_attempt", p_idx, a_idx, mono_ns, wall_iso))
            return (
                self._config.base_dir
                / self._config.batch_id
                / self._config.run_id
                / f"P{p_idx:02d}"
                / f"A{a_idx:02d}"
            )

    def record_event(
        self,
        event_type: str,
        value: Any = None,
        *,
        t_mono_ns: int | None = None,
    ) -> bool:
        ts = int(self._clock_ns() if t_mono_ns is None else t_mono_ns)
        if isinstance(value, str):
            value_json = json.dumps(value, ensure_ascii=False)
        else:
            value_json = json.dumps(value, ensure_ascii=False, separators=(",", ":"), default=str)
        return self._enqueue(("row", "events", (ts, str(event_type), value_json)))

    def record_chassis(
        self,
        *,
        cmd_vx_mm_s: float | None = None,
        cmd_wz_rad_s: float | None = None,
        fb_vx_mm_s: float | None = None,
        fb_wz_rad_s: float | None = None,
        velocity_source: str = "",
        stale_wheels: list[str] | tuple[str, ...] | str = "",
        odom_x_mm: float | None = None,
        currents_a: dict[str, float | None] | None = None,
        speeds_rpm: dict[str, float | None] | None = None,
        bus_v: float | None = None,
        t_mono_ns: int | None = None,
    ) -> bool:
        ts = int(self._clock_ns() if t_mono_ns is None else t_mono_ns)
        if isinstance(stale_wheels, (list, tuple)):
            stale_str = ";".join(str(w) for w in stale_wheels)
        else:
            stale_str = str(stale_wheels or "")
        cur_map = currents_a or {}
        spd_map = speeds_rpm or {}
        row = (
            ts,
            _format_float(cmd_vx_mm_s),
            _format_float(cmd_wz_rad_s),
            _format_float(fb_vx_mm_s),
            _format_float(fb_wz_rad_s),
            str(velocity_source or ""),
            stale_str,
            _format_float(odom_x_mm),
            _format_float(cur_map.get("A")),
            _format_float(cur_map.get("B")),
            _format_float(cur_map.get("C")),
            _format_float(cur_map.get("D")),
            _format_float(spd_map.get("A")),
            _format_float(spd_map.get("B")),
            _format_float(spd_map.get("C")),
            _format_float(spd_map.get("D")),
            _format_float(bus_v),
        )
        return self._enqueue(("row", "chassis", row))

    def record_chassis_snapshot(
        self,
        state: dict[str, Any],
        *,
        t_mono_ns: int | None = None,
    ) -> bool:
        if not isinstance(state, dict):
            return False
        ts = int(self._clock_ns() if t_mono_ns is None else t_mono_ns)
        target = state.get("target") or (0.0, 0.0)
        try:
            cmd_vx_mm_s = _finite_float_or_none(target[0])
            cmd_vx_mm_s = cmd_vx_mm_s * 1000.0 if cmd_vx_mm_s is not None else None
            cmd_wz_rad_s = _finite_float_or_none(target[1])
        except (IndexError, TypeError):
            cmd_vx_mm_s, cmd_wz_rad_s = None, None

        telemetry = state.get("telemetry") or {}
        motor_monitoring = state.get("motor_monitoring") or {}
        vel_info = state.get("chassis_velocity")
        if vel_info is None and (telemetry or motor_monitoring):
            vel_info = resolve_chassis_velocity(telemetry or None, motor_monitoring or None)

        odom = state.get("odom") or {}
        fb_vx_mm_s = None
        fb_wz_rad_s = None
        velocity_source = ""
        stale_wheels: tuple[str, ...] | list[str] = ()
        if isinstance(vel_info, dict):
            vx_m_s = _finite_float_or_none(vel_info.get("vx_m_s"))
            if vx_m_s is not None:
                fb_vx_mm_s = vx_m_s * 1000.0
            fb_wz_rad_s = _finite_float_or_none(vel_info.get("wz_rad_s"))
            velocity_source = str(vel_info.get("source") or "")
            stale_wheels = vel_info.get("stale_wheels") or ()
        else:
            velocity_source = str(odom.get("odom_source") or "")
            stale_wheels = odom.get("stale_wheels") or ()

        odom_x_mm = _finite_float_or_none(odom.get("x_mm"))
        currents_a = {
            w: _extract_fresh_sdo_field(motor_monitoring, w, "CURRENT") for w in ("A", "B", "C", "D")
        }
        speeds_rpm = {
            w: _extract_fresh_sdo_field(motor_monitoring, w, "VELOCITY") for w in ("A", "B", "C", "D")
        }
        bus_v = _finite_float_or_none(telemetry.get("voltage_v"))
        if bus_v is None:
            fresh_v = [
                val
                for w in ("A", "B", "C", "D")
                if (val := _extract_fresh_sdo_field(motor_monitoring, w, "VOLTAGE")) is not None
            ]
            if fresh_v:
                bus_v = sum(fresh_v) / len(fresh_v)

        return self.record_chassis(
            cmd_vx_mm_s=cmd_vx_mm_s,
            cmd_wz_rad_s=cmd_wz_rad_s,
            fb_vx_mm_s=fb_vx_mm_s,
            fb_wz_rad_s=fb_wz_rad_s,
            velocity_source=velocity_source,
            stale_wheels=stale_wheels,
            odom_x_mm=odom_x_mm,
            currents_a=currents_a,
            speeds_rpm=speeds_rpm,
            bus_v=bus_v,
            t_mono_ns=ts,
        )

    def record_imu(
        self,
        ax: float | None,
        ay: float | None,
        az: float | None,
        gx: float | None,
        gy: float | None,
        gz: float | None,
        pitch_deg: float | None,
        roll_deg: float | None,
        rel_yaw_deg: float | None = None,
        *,
        valid: bool = True,
        t_mono_ns: int | None = None,
    ) -> bool:
        ts = int(self._clock_ns() if t_mono_ns is None else t_mono_ns)
        ax_v = _finite_float_or_none(ax)
        ay_v = _finite_float_or_none(ay)
        az_v = _finite_float_or_none(az)
        gx_v = _finite_float_or_none(gx)
        gy_v = _finite_float_or_none(gy)
        gz_v = _finite_float_or_none(gz)
        p_v = _finite_float_or_none(pitch_deg)
        r_v = _finite_float_or_none(roll_deg)
        y_v = _finite_float_or_none(rel_yaw_deg)
        eff_valid = bool(
            valid
            and all(v is not None for v in (ax_v, ay_v, az_v, gx_v, gy_v, gz_v, p_v, r_v))
        )
        return self._enqueue(
            (
                "imu_raw",
                ts,
                ax_v,
                ay_v,
                az_v,
                gx_v,
                gy_v,
                gz_v,
                p_v,
                r_v,
                y_v,
                eff_valid,
            )
        )

    def record_imu_dict(
        self,
        data: dict[str, Any],
        *,
        valid: bool = True,
        t_mono_ns: int | None = None,
    ) -> bool:
        if not isinstance(data, dict):
            return False
        accel = data.get("accel") or (None, None, None)
        gyro = data.get("gyro") or (None, None, None)
        try:
            ax, ay, az = accel[0], accel[1], accel[2]
        except (IndexError, TypeError):
            ax = ay = az = None
        try:
            gx, gy, gz = gyro[0], gyro[1], gyro[2]
        except (IndexError, TypeError):
            gx = gy = gz = None
        return self.record_imu(
            ax=ax,
            ay=ay,
            az=az,
            gx=gx,
            gy=gy,
            gz=gz,
            pitch_deg=data.get("pitch_deg"),
            roll_deg=data.get("roll_deg"),
            rel_yaw_deg=data.get("rel_yaw_deg"),
            valid=valid,
            t_mono_ns=t_mono_ns,
        )

    def record_sensor(
        self,
        force_n: float | None,
        torque_nm: float | None,
        *,
        force_zeroed_n: float | None = None,
        torque_zeroed_nm: float | None = None,
        overload_tripped: bool = False,
        valid: bool = True,
        seq: int | None = None,
        t_mono_ns: int | None = None,
    ) -> bool:
        ts = int(self._clock_ns() if t_mono_ns is None else t_mono_ns)
        seq_id = next(self._sensor_seq) if seq is None else int(seq)
        f_val = _finite_float_or_none(force_n)
        t_val = _finite_float_or_none(torque_nm)
        fz_val = f_val if force_zeroed_n is None else _finite_float_or_none(force_zeroed_n)
        tz_val = t_val if torque_zeroed_nm is None else _finite_float_or_none(torque_zeroed_nm)
        eff_valid = bool(valid and f_val is not None and t_val is not None)
        if not eff_valid:
            fz_out = _format_float(fz_val) if force_zeroed_n is not None else ""
            tz_out = _format_float(tz_val) if torque_zeroed_nm is not None else ""
        else:
            fz_out = _format_float(fz_val)
            tz_out = _format_float(tz_val)
        row = (
            ts,
            seq_id,
            _format_float(f_val),
            _format_float(t_val),
            fz_out,
            tz_out,
            "True" if bool(overload_tripped) else "False",
            "True" if eff_valid else "False",
        )
        return self._enqueue(("row", "sensor", row))

    def record_axes(
        self,
        pen_mm: float | None,
        cut_deg: float | None,
        *,
        pen_fresh: bool | None = None,
        cut_fresh: bool | None = None,
        t_mono_ns: int | None = None,
    ) -> bool:
        """记录贯入位移与剪切角位移；断数或 None 时绝不标记 ``fresh=True``。"""
        ts = int(self._clock_ns() if t_mono_ns is None else t_mono_ns)
        pen_val = _finite_float_or_none(pen_mm)
        cut_val = _finite_float_or_none(cut_deg)
        eff_pen_fresh = bool(pen_val is not None if pen_fresh is None else (bool(pen_fresh) and pen_val is not None))
        eff_cut_fresh = bool(cut_val is not None if cut_fresh is None else (bool(cut_fresh) and cut_val is not None))
        row = (
            ts,
            _format_float(pen_val),
            "True" if eff_pen_fresh else "False",
            _format_float(cut_val),
            "True" if eff_cut_fresh else "False",
        )
        return self._enqueue(("row", "axes", row))

    def record_vision_index(
        self,
        request_id: str,
        sample_id: str,
        sequence: int | None,
        pair_ok: bool | None,
        ref_ok: bool | None,
        decision: str,
        sample_dir: str | Path,
        sidecar_path: str | Path | None = "",
    ) -> bool:
        seq_str = "" if sequence is None else str(int(sequence))
        pair_str = "" if pair_ok is None else ("True" if bool(pair_ok) else "False")
        ref_str = "" if ref_ok is None else ("True" if bool(ref_ok) else "False")
        row = (
            str(request_id or ""),
            str(sample_id or ""),
            seq_str,
            pair_str,
            ref_str,
            str(decision or ""),
            str(sample_dir or ""),
            str(sidecar_path or ""),
        )
        return self._enqueue(("row", "vision_index", row))

    def flush(self, timeout: float = 5.0) -> bool:
        with self._state_lock:
            if self._closed and not self._thread.is_alive():
                return True
        done = threading.Event()
        self._queue.put(("flush", done))
        return bool(done.wait(max(0.05, float(timeout))))

    def close(self, timeout: float = 5.0) -> None:
        with self._state_lock:
            if self._closed:
                already_closed = True
            else:
                self._closed = True
                already_closed = False
                self._queue.put(("close", int(self._clock_ns()), datetime.now().astimezone().isoformat(timespec="milliseconds")))
        if not already_closed and self._thread.is_alive():
            self._thread.join(timeout=max(0.1, float(timeout)))

    def __enter__(self) -> "ExperimentRecorder":
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        self.close()

    def _writer_loop(self) -> None:
        active_dir: Path | None = None
        active_point_id = f"P{self._config.point_idx:02d}"
        active_attempt_id = f"A{self._config.attempt_idx:02d}"
        run_meta: dict[str, Any] = {}
        files: dict[str, Any] = {}
        writers: dict[str, csv.writer] = {}
        counts: dict[str, int] = {name: 0 for name in STREAM_HEADERS}
        imu_last_t_ns: int | None = None
        imu_rel_yaw_deg = 0.0
        last_flush_s = time.monotonic()

        def _flush_files() -> None:
            for fh in files.values():
                try:
                    fh.flush()
                except Exception as exc:
                    with self._state_lock:
                        self._errors.append(f"flush error: {exc}")

        def _close_attempt(end_mono_ns: int | None, end_wall_iso: str | None) -> None:
            nonlocal active_dir
            _flush_files()
            for fh in files.values():
                try:
                    fh.close()
                except Exception:
                    pass
            files.clear()
            writers.clear()
            if active_dir is not None and run_meta:
                payload = dict(run_meta)
                payload["counts"] = dict(counts)
                if end_mono_ns is not None:
                    payload["end_mono_ns"] = int(end_mono_ns)
                if end_wall_iso is not None:
                    payload["end_wall_time_iso"] = end_wall_iso
                try:
                    _write_json_atomic(active_dir / "run.json", payload)
                except Exception as exc:
                    with self._state_lock:
                        self._errors.append(f"run.json close error: {exc}")
            active_dir = None

        def _open_attempt(point_idx: int, attempt_idx: int, start_mono_ns: int, wall_iso: str) -> None:
            nonlocal active_dir, active_point_id, active_attempt_id, run_meta, counts, imu_last_t_ns, imu_rel_yaw_deg
            if active_dir is not None:
                _close_attempt(start_mono_ns, wall_iso)
            active_point_id = f"P{point_idx:02d}"
            active_attempt_id = f"A{attempt_idx:02d}"
            target_dir = (
                self._config.base_dir
                / self._config.batch_id
                / self._config.run_id
                / active_point_id
                / active_attempt_id
            )
            target_dir.mkdir(parents=True, exist_ok=True)
            active_dir = target_dir
            counts = {name: 0 for name in STREAM_HEADERS}
            imu_last_t_ns = None
            imu_rel_yaw_deg = 0.0

            cfg_dict = asdict(self._config)
            cfg_dict["base_dir"] = str(self._config.base_dir)
            cfg_dict["point_idx"] = int(point_idx)
            cfg_dict["attempt_idx"] = int(attempt_idx)
            run_meta = {
                "schema": "rover_trial_run_v1",
                "batch_id": self._config.batch_id,
                "run_id": self._config.run_id,
                "point_idx": int(point_idx),
                "attempt_idx": int(attempt_idx),
                "point_id": active_point_id,
                "attempt_id": active_attempt_id,
                "group": self._config.group,
                "soil_density": self._config.soil_density,
                "calib_yaml": str(self._config.calib_yaml or ""),
                "probe_offset_y_in_body_mm": float(self._config.probe_offset_y_in_body_mm),
                "force_limit_n": float(self._config.force_limit_n),
                "torque_limit_nm": float(self._config.torque_limit_nm),
                "wall_time_iso": wall_iso,
                "start_mono_ns": int(start_mono_ns),
                "attempt_dir": str(target_dir),
                "extra": dict(self._config.extra_meta),
            }
            _write_json_atomic(target_dir / "run.json", run_meta)

            for stream_name, cols in STREAM_HEADERS.items():
                csv_path = target_dir / f"{stream_name}.csv"
                fh = csv_path.open("w", encoding="utf-8", newline="")
                wr = csv.writer(fh)
                wr.writerow(cols)
                fh.flush()
                files[stream_name] = fh
                writers[stream_name] = wr

        def _handle_item(item: tuple) -> tuple[bool, int | None, str | None]:
            nonlocal imu_last_t_ns, imu_rel_yaw_deg
            kind = item[0]
            if kind == "open_attempt":
                _, p_idx, a_idx, start_mono_ns, wall_iso = item
                _open_attempt(p_idx, a_idx, start_mono_ns, wall_iso)
                return False, None, None
            if kind == "flush":
                _flush_files()
                item[1].set()
                return False, None, None
            if kind == "close":
                return True, int(item[1]), str(item[2])
            if kind == "row":
                _, stream_name, row = item
                wr = writers.get(stream_name)
                if wr is None:
                    return False, None, None
                if stream_name == "events":
                    ts, event_type, value_json = row
                    wr.writerow((ts, active_point_id, active_attempt_id, event_type, value_json))
                else:
                    wr.writerow(row)
                counts[stream_name] += 1
                return False, None, None
            if kind == "imu_raw":
                _, ts, ax, ay, az, gx, gy, gz, p_deg, r_deg, rel_yaw, eff_valid = item
                wr = writers.get("imu")
                if wr is None:
                    return False, None, None
                if rel_yaw is not None:
                    yaw_val = rel_yaw
                    imu_rel_yaw_deg = float(rel_yaw)
                    imu_last_t_ns = ts
                elif eff_valid:
                    if imu_last_t_ns is not None and ax is not None and ay is not None and az is not None:
                        dt = (ts - imu_last_t_ns) * 1e-9
                        g_norm = math.sqrt(ax * ax + ay * ay + az * az)
                        if 0.0 < dt <= 0.5 and g_norm > 1.0 and gx is not None and gy is not None and gz is not None:
                            wz = (gx * ax + gy * ay + gz * az) / g_norm
                            imu_rel_yaw_deg += math.degrees(wz * dt)
                    imu_last_t_ns = ts
                    yaw_val = imu_rel_yaw_deg
                else:
                    yaw_val = None
                    imu_last_t_ns = None
                wr.writerow(
                    (
                        ts,
                        _format_float(ax),
                        _format_float(ay),
                        _format_float(az),
                        _format_float(gx),
                        _format_float(gy),
                        _format_float(gz),
                        _format_float(p_deg),
                        _format_float(r_deg),
                        _format_float(yaw_val),
                        "True" if eff_valid else "False",
                    )
                )
                counts["imu"] += 1
                return False, None, None
            return False, None, None

        should_stop = False
        close_mono_ns: int | None = None
        close_wall_iso: str | None = None
        try:
            while not should_stop:
                try:
                    item = self._queue.get(timeout=self._flush_interval_s)
                    stop, c_ns, c_iso = _handle_item(item)
                    if stop:
                        should_stop = True
                        close_mono_ns = c_ns
                        close_wall_iso = c_iso
                        break
                    # 连续批处理队列中的剩余积压项，避免逐条循环阻塞
                    for _ in range(256):
                        try:
                            nxt = self._queue.get_nowait()
                        except queue.Empty:
                            break
                        stop, c_ns, c_iso = _handle_item(nxt)
                        if stop:
                            should_stop = True
                            close_mono_ns = c_ns
                            close_wall_iso = c_iso
                            break
                except queue.Empty:
                    pass
                now_s = time.monotonic()
                if now_s - last_flush_s >= self._flush_interval_s:
                    _flush_files()
                    last_flush_s = now_s

            # 退出前排空所有关闭前已入队的项
            while True:
                try:
                    rem = self._queue.get_nowait()
                except queue.Empty:
                    break
                if rem[0] != "close":
                    _handle_item(rem)
        except Exception as exc:
            with self._state_lock:
                self._errors.append(f"writer loop error: {exc}")
        finally:
            _close_attempt(close_mono_ns, close_wall_iso)

# -*- coding: utf-8 -*-
"""第 7 章隐伏石块识别：第 6 章离线因果建模、留一交叉验证与模型导出管线。

严格限制：
1. 模型输入特征通道仅允许使用车载可测轴向通道 ``(z_mm, force_n, t_s)``；
   严禁将第 6 章试验中的侧向力 ``Fx/Fy`` 或弯矩 ``Tx/Ty`` 输入特征提取器或回归模型。
2. 第 6 章 ``Fx/Fy``（仅以 ``aux_f_lat_n = hypot(Fx, Fy)`` 保存）只允许作为训练集真实触石
   起点的辅助核对标注，推理与评测阶段均只依赖轴向通道。
3. 所有重采样、平滑与滑窗斜率计算必须严格因果：仅使用当前及历史采样点 ``<= z_k``。
4. 交叉验证必须按“整条试次曲线”留一法（LOOCV）进行：每个折的基准包络、均值/方差、
   标准化参数和逻辑回归权重均严格只在训练折内拟合，杜绝曲线间与跨折信息泄漏。
"""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
import math
import sys
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any, Sequence

import numpy as np
import openpyxl
from scipy.optimize import minimize

PROJECT_ROOT = Path(__file__).resolve().parent.parent
DEFAULT_CH6_DATA_DIR = Path(r"C:\Users\www61\OneDrive\JLU\项目文件\2026-12-含石块工况试验")
DEFAULT_NORMAL_BASELINE_CSV = Path(
    r"C:\Users\www61\OneDrive\JLU\大论文\章节\七\机器视觉试验\_工作记录\20261214_6.3含岩石工况撰写\normal_baseline_penetration.csv"
)
DEFAULT_MODEL_OUTPUT = PROJECT_ROOT / "fusion_control" / "config" / "hidden_rock_logreg.json"

ALLOWED_INPUT_CHANNELS = ("z_mm", "force_n", "t_s")
FEATURE_NAMES = ("rel_dev", "excess_n", "df_dz", "sustain_steps")

CONDITION_FOLDERS = (
    "基准",
    "小石块_20mm",
    "小石块_50mm",
    "小石块_80mm",
    "中石块_20mm",
    "中石块_50mm",
    "中石块_80mm",
    "大石块_20mm",
    "大石块_50mm",
    "大石块_80mm",
)

# 第 6 章《贯入试验数据分析报告》核查：基准 #01（88.7 N）剔除，下列 5 条含石块工况近基准平滑未触石试次单列审计
EXCLUDED_ANOMALOUS_BASELINE = "基准/pen_motor_20261212_150456_01.xlsx"
EXCLUDED_SMOOTH_TRIALS = frozenset(
    {
        "小石块_20mm/pen_motor_20261212_165730_05.xlsx",
        "中石块_20mm/pen_motor_20261212_162052_04.xlsx",
        "中石块_50mm/pen_motor_20261212_162940_03.xlsx",
        "中石块_50mm/pen_motor_20261212_163109_04.xlsx",
        "中石块_80mm/pen_motor_20261212_163821_01.xlsx",
    }
)


@dataclass
class TrialCurve:
    """单条贯入试验曲线（建模通道 ``z_mm/force_n/t_s`` 与辅助核对字段物理隔离）。"""

    trial_id: str
    group: str
    is_baseline: bool
    z_mm: np.ndarray
    force_n: np.ndarray
    t_s: np.ndarray
    source_path: str
    aux_f_lat_n: np.ndarray | None = None
    excluded_reason: str = ""


@dataclass(frozen=True)
class FeatureConfig:
    """因果滑窗特征与判定超参数。"""

    dz_step_mm: float = 0.5
    z_max_mm: float = 100.0
    k_sigma: float = 2.0
    window_steps: int = 6
    ema_alpha: float = 0.5
    margin_n: float = 2.0
    scale_floor_n: float = 3.0
    l2_reg: float = 5.0
    prob_threshold: float = 0.85
    confirm_steps: int = 2
    single_force_threshold_n: float = 50.0


def _read_xlsx_penetration_rows(xlsx_path: Path) -> tuple[list[tuple[Any, ...]], np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    wb = openpyxl.load_workbook(xlsx_path, read_only=True, data_only=True)
    try:
        sheet_name = "试验数据" if "试验数据" in wb.sheetnames else wb.sheetnames[0]
        ws = wb[sheet_name]
        all_rows = list(ws.iter_rows(values_only=True))
    finally:
        wb.close()
    if len(all_rows) < 2:
        raise ValueError(f"XLSX 数据不足: {xlsx_path}")

    header = [str(col or "").strip() for col in all_rows[0]]
    col_idx = {name: i for i, name in enumerate(header)}
    t_idx = col_idx.get("时间戳/ms", 0)
    z_idx = col_idx.get("贯入深度/mm", 1)
    fx_idx = col_idx.get("Fx/N", 2)
    fy_idx = col_idx.get("Fy/N", 3)
    fz_idx = col_idx.get("Fz/N", 4)

    valid_rows: list[tuple[Any, ...]] = []
    t_list: list[float] = []
    z_list: list[float] = []
    f_list: list[float] = []
    flat_list: list[float] = []
    for row in all_rows[1:]:
        if not row or row[t_idx] is None or row[z_idx] is None or row[fz_idx] is None:
            continue
        valid_rows.append(tuple(row))
        t_list.append(float(row[t_idx]) / 1000.0)
        z_list.append(float(row[z_idx]))
        # 试验报告约定轴向贯入阻力 F_pen = -F_z
        f_list.append(-float(row[fz_idx]))
        fx_v = float(row[fx_idx]) if fx_idx is not None and row[fx_idx] is not None else 0.0
        fy_v = float(row[fy_idx]) if fy_idx is not None and row[fy_idx] is not None else 0.0
        flat_list.append(math.hypot(fx_v, fy_v))

    return (
        valid_rows,
        np.asarray(z_list, dtype=np.float64),
        np.asarray(f_list, dtype=np.float64),
        np.asarray(t_list, dtype=np.float64),
        np.asarray(flat_list, dtype=np.float64),
    )


def _read_normal_baseline_csv(csv_path: Path) -> TrialCurve:
    with csv_path.open("r", encoding="utf-8-sig", newline="") as fp:
        rows = list(csv.DictReader(fp))
    if not rows:
        raise ValueError(f"基准 CSV 为空: {csv_path}")
    z_mm = np.asarray([float(r["s_mm"]) for r in rows], dtype=np.float64)
    force_n = np.asarray([float(r["All_axial_N"]) for r in rows], dtype=np.float64)
    t_s = np.asarray([float(r["Time_s"]) for r in rows], dtype=np.float64)
    aux_lat = np.asarray([float(r.get("All_F_lat_N", 0.0)) for r in rows], dtype=np.float64)
    return TrialCurve(
        trial_id=csv_path.name,
        group="基准_仿真",
        is_baseline=True,
        z_mm=z_mm,
        force_n=force_n,
        t_s=t_s,
        source_path=str(csv_path),
        aux_f_lat_n=aux_lat,
    )


def load_chapter6_dataset(
    data_dir: str | Path = DEFAULT_CH6_DATA_DIR,
    baseline_csv: str | Path = DEFAULT_NORMAL_BASELINE_CSV,
) -> tuple[list[TrialCurve], list[TrialCurve], dict[str, Any]]:
    """只读加载第 6 章含石块/无石块数据集，执行内容哈希去重与规范筛选。

    返回 ``(eval_trials, excluded_smooth_trials, audit_info)``。
    """
    root = Path(data_dir)
    if not root.is_dir():
        raise FileNotFoundError(f"未找到第 6 章试验数据目录: {root}")

    seen_hashes: dict[str, str] = {}
    duplicates: list[dict[str, str]] = []
    eval_trials: list[TrialCurve] = []
    excluded_smooth: list[TrialCurve] = []
    skipped_baseline_01: list[str] = []

    for sub in CONDITION_FOLDERS:
        sub_dir = root / sub
        if not sub_dir.is_dir():
            continue
        for xlsx_path in sorted(sub_dir.glob("pen_motor_*.xlsx")):
            trial_id = f"{sub}/{xlsx_path.name}"
            raw_rows, z_mm, force_n, t_s, aux_lat = _read_xlsx_penetration_rows(xlsx_path)
            content_hash = hashlib.sha256(repr(raw_rows).encode("utf-8")).hexdigest()
            if content_hash in seen_hashes:
                duplicates.append({"duplicate": trial_id, "original": seen_hashes[content_hash]})
                continue
            seen_hashes[content_hash] = trial_id

            if trial_id == EXCLUDED_ANOMALOUS_BASELINE:
                skipped_baseline_01.append(trial_id)
                continue

            curve = TrialCurve(
                trial_id=trial_id,
                group=sub,
                is_baseline=(sub == "基准"),
                z_mm=z_mm,
                force_n=force_n,
                t_s=t_s,
                source_path=str(xlsx_path),
                aux_f_lat_n=aux_lat,
            )
            if trial_id in EXCLUDED_SMOOTH_TRIALS:
                curve.excluded_reason = "ch6_report_smooth_near_baseline"
                excluded_smooth.append(curve)
            else:
                eval_trials.append(curve)

    b_csv = Path(baseline_csv)
    if not b_csv.is_file():
        raise FileNotFoundError(f"未找到无石基准 CSV: {b_csv}")
    eval_trials.append(_read_normal_baseline_csv(b_csv))

    audit = {
        "data_dir": str(root),
        "baseline_csv": str(b_csv),
        "duplicates_removed": duplicates,
        "anomalous_baselines_removed": skipped_baseline_01,
        "smooth_trials_excluded_from_cv": [tr.trial_id for tr in excluded_smooth],
        "n_eval_total": len(eval_trials),
        "n_eval_baselines": sum(1 for tr in eval_trials if tr.is_baseline),
        "n_eval_rock": sum(1 for tr in eval_trials if not tr.is_baseline),
    }
    return eval_trials, excluded_smooth, audit


def resample_axial_causal(
    z_mm: Sequence[float] | np.ndarray,
    force_n: Sequence[float] | np.ndarray,
    t_s: Sequence[float] | np.ndarray,
    *,
    dz_step_mm: float = 0.5,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """严格因果重采样至等间距深度网格 ``0, dz, 2*dz, ... <= max(z_mm)``。

    网格点 ``target_z`` 的插值仅允许读取首次跨越 ``target_z`` 的 ``(k-1, k)`` 邻接样本，
    且构造单调递增工作深度序列以屏蔽采样毛刺/微回跳。
    """
    z_arr = np.asarray(z_mm, dtype=np.float64).reshape(-1)
    f_arr = np.asarray(force_n, dtype=np.float64).reshape(-1)
    t_arr = np.asarray(t_s, dtype=np.float64).reshape(-1)
    if not (len(z_arr) == len(f_arr) == len(t_arr)):
        raise ValueError("z_mm, force_n, t_s 长度必须一致")
    finite = np.isfinite(z_arr) & np.isfinite(f_arr) & np.isfinite(t_arr)
    z_arr, f_arr, t_arr = z_arr[finite], f_arr[finite], t_arr[finite]
    if len(z_arr) == 0:
        raise ValueError("输入轴向曲线无有效有限数据点")

    # 按时间推进并强制工作深度因果非降（历史最高深度包络）
    z_mono = np.maximum.accumulate(np.maximum(0.0, z_arr))
    dz = float(dz_step_mm)
    if dz <= 0.0:
        raise ValueError(f"dz_step_mm 必须 > 0，收到 {dz_step_mm}")

    z_max = float(z_mono[-1])
    n_steps = int(math.floor(z_max / dz + 1e-9)) + 1
    z_grid = np.arange(n_steps, dtype=np.float64) * dz
    f_grid = np.empty(n_steps, dtype=np.float64)
    t_grid = np.empty(n_steps, dtype=np.float64)

    cursor = 0
    for j, target_z in enumerate(z_grid):
        while cursor + 1 < len(z_mono) and z_mono[cursor] < target_z:
            cursor += 1
        if cursor == 0 or z_mono[cursor] <= z_mono[cursor - 1] or z_mono[cursor] < target_z:
            f_grid[j] = f_arr[cursor]
            t_grid[j] = t_arr[cursor]
        else:
            alpha = float((target_z - z_mono[cursor - 1]) / (z_mono[cursor] - z_mono[cursor - 1]))
            alpha = min(1.0, max(0.0, alpha))
            f_grid[j] = f_arr[cursor - 1] + alpha * (f_arr[cursor] - f_arr[cursor - 1])
            t_grid[j] = t_arr[cursor - 1] + alpha * (t_arr[cursor] - t_arr[cursor - 1])
    return z_grid, f_grid, t_grid


def _causal_backward_slope(x_grid: np.ndarray, y_vals: np.ndarray, window_steps: int) -> np.ndarray:
    n = len(y_vals)
    slopes = np.zeros(n, dtype=np.float64)
    w = max(1, int(window_steps))
    for k in range(1, n):
        k0 = max(0, k - w)
        xw = x_grid[k0 : k + 1]
        yw = y_vals[k0 : k + 1]
        dx = xw - np.mean(xw)
        dy = yw - np.mean(yw)
        denom = float(np.dot(dx, dx))
        slopes[k] = float(np.dot(dx, dy) / denom) if denom > 1e-12 else 0.0
    return slopes


def build_baseline_envelope(
    baseline_curves: Sequence[tuple[np.ndarray, np.ndarray, np.ndarray] | TrialCurve],
    *,
    dz_step_mm: float = 0.5,
    z_max_mm: float = 100.0,
    k_sigma: float = 2.0,
    ema_alpha: float = 0.5,
    window_steps: int = 6,
) -> dict[str, np.ndarray]:
    """仅依据训练折内无石基准曲线 ``(z_mm, force_n, t_s)`` 构造随深度的轴向力上包络。"""
    if not baseline_curves:
        raise ValueError("baseline_curves 不能为空")
    dz = float(dz_step_mm)
    n_grid = int(round(float(z_max_mm) / dz)) + 1
    z_grid = np.arange(n_grid, dtype=np.float64) * dz

    curves_interp: list[np.ndarray] = []
    slopes_interp: list[np.ndarray] = []
    alpha = float(ema_alpha)
    for item in baseline_curves:
        if isinstance(item, TrialCurve):
            z_raw, f_raw, t_raw = item.z_mm, item.force_n, item.t_s
        else:
            z_raw, f_raw, t_raw = item
        zg, fg, _ = resample_axial_causal(z_raw, f_raw, t_raw, dz_step_mm=dz)
        fs = np.empty_like(fg)
        fs[0] = fg[0]
        for k in range(1, len(fg)):
            fs[k] = alpha * fg[k] + (1.0 - alpha) * fs[k - 1]
        fc = np.interp(z_grid, zg, fs)
        curves_interp.append(fc)
        slopes_interp.append(_causal_backward_slope(z_grid, fc, window_steps))

    mat = np.vstack(curves_interp)
    sl_mat = np.vstack(slopes_interp)
    mean_n = np.mean(mat, axis=0)
    std_n = np.std(mat, axis=0, ddof=1) if len(mat) > 1 else np.zeros_like(mean_n)
    max_n = np.max(mat, axis=0)
    upper_n = np.maximum(max_n, mean_n + float(k_sigma) * std_n)
    return {
        "z_grid_mm": z_grid,
        "mean_n": mean_n,
        "std_n": std_n,
        "upper_n": upper_n,
        "slope_upper_n_per_mm": np.max(sl_mat, axis=0),
    }


def extract_causal_features(
    z_mm: Sequence[float] | np.ndarray,
    force_n: Sequence[float] | np.ndarray,
    t_s: Sequence[float] | np.ndarray,
    envelope: dict[str, Any],
    *,
    dz_step_mm: float = 0.5,
    window_steps: int = 6,
    ema_alpha: float = 0.5,
    margin_n: float = 2.0,
    scale_floor_n: float = 3.0,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """严格仅用轴向通道 ``(z_mm, force_n, t_s)`` 提取因果滑动窗口特征。

    特征列固定为 ``[rel_dev, excess_n, df_dz, sustain_steps]``：
    - ``rel_dev``：相对包络偏离度 ``(F_smooth - env_upper) / max(env_upper, scale_floor_n)``；
    - ``excess_n``：超基准上包络绝对裕量 ``F_smooth - env_upper`` (N)；
    - ``df_dz``：因果后向滑窗局部增长率 ``dF/dz`` (N/mm)；
    - ``sustain_steps``：连续超出包络 ``margin_n`` 的持续步长。
    """
    zg, fg, _ = resample_axial_causal(z_mm, force_n, t_s, dz_step_mm=dz_step_mm)
    alpha = float(ema_alpha)
    fs = np.empty_like(fg)
    fs[0] = fg[0]
    for k in range(1, len(fg)):
        fs[k] = alpha * fg[k] + (1.0 - alpha) * fs[k - 1]

    env_z = np.asarray(envelope["z_grid_mm"], dtype=np.float64)
    env_u_grid = np.asarray(envelope["upper_n"], dtype=np.float64)
    env_u = np.interp(zg, env_z, env_u_grid)

    excess = fs - env_u
    rel_dev = excess / np.maximum(env_u, float(scale_floor_n))
    df_dz = _causal_backward_slope(zg, fs, window_steps)

    sustain = np.zeros_like(fs)
    run = 0
    m_thr = float(margin_n)
    for k in range(len(fs)):
        if excess[k] > m_thr:
            run += 1
        else:
            run = 0
        sustain[k] = float(run)

    X = np.column_stack([rel_dev, excess, df_dz, sustain])
    return zg, fs, X


def fit_logistic_regression(
    X: np.ndarray,
    y: np.ndarray,
    *,
    l2_reg: float = 5.0,
) -> dict[str, Any]:
    """训练轻量化类平衡 L2 正则化逻辑回归（标准化参数仅基于输入 ``X`` 拟合）。"""
    X_arr = np.asarray(X, dtype=np.float64)
    y_arr = np.asarray(y, dtype=np.float64).reshape(-1)
    if X_arr.ndim != 2 or X_arr.shape[0] != len(y_arr):
        raise ValueError("训练特征矩阵与标签维度不匹配")

    mean = np.mean(X_arr, axis=0)
    std = np.maximum(np.std(X_arr, axis=0), 1e-6)
    Xs = (X_arr - mean) / std

    n_samples = float(len(y_arr))
    n_pos = max(1, int(np.sum(y_arr >= 0.5)))
    n_neg = max(1, int(np.sum(y_arr < 0.5)))
    sample_w = np.where(y_arr >= 0.5, n_samples / (2.0 * n_pos), n_samples / (2.0 * n_neg))
    l2 = float(l2_reg)

    def _loss_and_grad(params: np.ndarray) -> tuple[float, np.ndarray]:
        w = params[:-1]
        b = params[-1]
        logits = np.clip(Xs @ w + b, -30.0, 30.0)
        probs = 1.0 / (1.0 + np.exp(-logits))
        loss = float(np.mean(sample_w * (np.logaddexp(0.0, logits) - y_arr * logits)))
        loss += 0.5 * (l2 / n_samples) * float(np.dot(w, w))
        err = sample_w * (probs - y_arr) / n_samples
        gw = Xs.T @ err + (l2 / n_samples) * w
        gb = float(np.sum(err))
        return loss, np.append(gw, gb)

    res = minimize(_loss_and_grad, np.zeros(X_arr.shape[1] + 1, dtype=np.float64), jac=True, method="L-BFGS-B")
    return {
        "weights": res.x[:-1].astype(np.float64),
        "bias": float(res.x[-1]),
        "mean": mean.astype(np.float64),
        "std": std.astype(np.float64),
        "converged": bool(res.success),
    }


def predict_probabilities(X: np.ndarray, model_params: dict[str, Any]) -> np.ndarray:
    """纯 NumPy 逻辑回归前向概率输出（无 sklearn/scipy 运行时依赖）。"""
    X_arr = np.asarray(X, dtype=np.float64)
    mean = np.asarray(model_params["mean"], dtype=np.float64)
    std = np.maximum(np.asarray(model_params["std"], dtype=np.float64), 1e-6)
    weights = np.asarray(model_params["weights"], dtype=np.float64)
    bias = float(model_params["bias"])
    logits = np.clip(((X_arr - mean) / std) @ weights + bias, -30.0, 30.0)
    return 1.0 / (1.0 + np.exp(-logits))


def detect_sustained_alarm(
    z_grid: np.ndarray,
    force_smooth: np.ndarray,
    values: np.ndarray,
    threshold: float,
    confirm_steps: int,
) -> tuple[bool, float | None, float | None]:
    """检测连续 ``confirm_steps`` 步满足 ``values >= threshold`` 的首个预警深度。"""
    vals = np.asarray(values, dtype=np.float64).reshape(-1)
    k_need = max(1, int(confirm_steps))
    run = 0
    for idx, val in enumerate(vals):
        if math.isfinite(val) and val >= float(threshold):
            run += 1
            if run >= k_need:
                return True, float(z_grid[idx]), float(force_smooth[idx])
        else:
            run = 0
    return False, None, None


def _build_fold_training_matrices(
    train_trials: Sequence[TrialCurve],
    envelope: dict[str, Any],
    cfg: FeatureConfig,
) -> tuple[np.ndarray, np.ndarray]:
    X_list: list[np.ndarray] = []
    y_list: list[np.ndarray] = []
    env_z = envelope["z_grid_mm"]
    env_u_grid = envelope["upper_n"]

    for tr in train_trials:
        zg, fs, X = extract_causal_features(
            tr.z_mm,
            tr.force_n,
            tr.t_s,
            envelope,
            dz_step_mm=cfg.dz_step_mm,
            window_steps=cfg.window_steps,
            ema_alpha=cfg.ema_alpha,
            margin_n=cfg.margin_n,
            scale_floor_n=cfg.scale_floor_n,
        )
        if tr.is_baseline:
            X_list.append(X)
            y_list.append(np.zeros(len(zg), dtype=np.float64))
            continue

        # 仅利用训练折内部曲线的轴向超额或辅助核对侧向力标注触石起点之后时段；
        # aux_f_lat_n 绝不进入特征矩阵 X，且测试折完全盲测。
        env_u = np.interp(zg, env_z, env_u_grid)
        if tr.aux_f_lat_n is not None and len(tr.aux_f_lat_n) == len(tr.z_mm):
            flat_g = np.interp(zg, np.maximum.accumulate(np.maximum(0.0, tr.z_mm)), tr.aux_f_lat_n)
            hit = (fs - env_u > 10.0) | (flat_g > 8.0)
        else:
            hit = fs - env_u > 10.0

        y = np.zeros(len(zg), dtype=np.float64)
        if np.any(hit):
            k_on = int(np.flatnonzero(hit)[0])
            y[k_on:] = 1.0
        # 剔除触石前微扰过渡带样本，使正负类训练标签清晰边界化
        keep = (y >= 0.5) | (X[:, 1] < cfg.margin_n)
        if np.any(keep):
            X_list.append(X[keep])
            y_list.append(y[keep])

    return np.vstack(X_list), np.concatenate(y_list)


def run_loocv(
    eval_trials: Sequence[TrialCurve],
    cfg: FeatureConfig = FeatureConfig(),
) -> dict[str, Any]:
    """按整条试次曲线执行严格无泄漏留一法交叉验证，并与单阈值法定量对比。"""
    per_trial: list[dict[str, Any]] = []
    baseline_results: list[dict[str, Any]] = []
    rock_results: list[dict[str, Any]] = []
    lead_depths_vs_single: list[float] = []

    for i, test_tr in enumerate(eval_trials):
        train_trs = [tr for j, tr in enumerate(eval_trials) if j != i]
        train_bases = [tr for tr in train_trs if tr.is_baseline]
        fold_env = build_baseline_envelope(
            train_bases,
            dz_step_mm=cfg.dz_step_mm,
            z_max_mm=cfg.z_max_mm,
            k_sigma=cfg.k_sigma,
            ema_alpha=cfg.ema_alpha,
            window_steps=cfg.window_steps,
        )
        X_tr, y_tr = _build_fold_training_matrices(train_trs, fold_env, cfg)
        fold_model = fit_logistic_regression(X_tr, y_tr, l2_reg=cfg.l2_reg)

        zg_te, fs_te, X_te = extract_causal_features(
            test_tr.z_mm,
            test_tr.force_n,
            test_tr.t_s,
            fold_env,
            dz_step_mm=cfg.dz_step_mm,
            window_steps=cfg.window_steps,
            ema_alpha=cfg.ema_alpha,
            margin_n=cfg.margin_n,
            scale_floor_n=cfg.scale_floor_n,
        )
        probs = predict_probabilities(X_te, fold_model)

        lr_hit, lr_z, lr_f = detect_sustained_alarm(
            zg_te, fs_te, probs, cfg.prob_threshold, cfg.confirm_steps
        )
        st_hit, st_z, st_f = detect_sustained_alarm(
            zg_te, fs_te, fs_te, cfg.single_force_threshold_n, 1
        )
        lead_mm = (st_z - lr_z) if (lr_hit and st_hit and st_z is not None and lr_z is not None) else None
        if not test_tr.is_baseline and lead_mm is not None:
            lead_depths_vs_single.append(float(lead_mm))

        row = {
            "trial_id": test_tr.trial_id,
            "group": test_tr.group,
            "is_baseline": bool(test_tr.is_baseline),
            "z_max_mm": float(zg_te[-1]),
            "peak_force_n": float(np.max(fs_te)),
            "max_prob": float(np.max(probs)),
            "logreg_alarm": bool(lr_hit),
            "logreg_warn_depth_mm": lr_z,
            "logreg_warn_force_n": lr_f,
            "single_thresh_alarm": bool(st_hit),
            "single_thresh_depth_mm": st_z,
            "single_thresh_force_n": st_f,
            "lead_depth_vs_single_mm": lead_mm,
        }
        per_trial.append(row)
        if test_tr.is_baseline:
            baseline_results.append(row)
        else:
            rock_results.append(row)

    n_base = len(baseline_results)
    n_rock = len(rock_results)
    lr_fp = sum(1 for r in baseline_results if r["logreg_alarm"])
    lr_fn = sum(1 for r in rock_results if not r["logreg_alarm"])
    st_fp = sum(1 for r in baseline_results if r["single_thresh_alarm"])
    st_fn = sum(1 for r in rock_results if not r["single_thresh_alarm"])

    return {
        "n_baselines": n_base,
        "n_rock_trials": n_rock,
        "logreg": {
            "false_positives": lr_fp,
            "false_alarm_rate": (lr_fp / n_base) if n_base else 0.0,
            "false_negatives": lr_fn,
            "miss_rate": (lr_fn / n_rock) if n_rock else 0.0,
            "detected_count": n_rock - lr_fn,
        },
        "single_threshold": {
            "threshold_n": float(cfg.single_force_threshold_n),
            "false_positives": st_fp,
            "false_alarm_rate": (st_fp / n_base) if n_base else 0.0,
            "false_negatives": st_fn,
            "miss_rate": (st_fn / n_rock) if n_rock else 0.0,
            "detected_count": n_rock - st_fn,
        },
        "lead_warning_depth_mm": {
            "compared_trials": len(lead_depths_vs_single),
            "mean_mm": float(np.mean(lead_depths_vs_single)) if lead_depths_vs_single else None,
            "median_mm": float(np.median(lead_depths_vs_single)) if lead_depths_vs_single else None,
            "min_mm": float(np.min(lead_depths_vs_single)) if lead_depths_vs_single else None,
            "max_mm": float(np.max(lead_depths_vs_single)) if lead_depths_vs_single else None,
        },
        "per_trial": per_trial,
    }


def train_and_export_model(
    *,
    data_dir: str | Path = DEFAULT_CH6_DATA_DIR,
    baseline_csv: str | Path = DEFAULT_NORMAL_BASELINE_CSV,
    output_path: str | Path = DEFAULT_MODEL_OUTPUT,
    cfg: FeatureConfig = FeatureConfig(),
) -> dict[str, Any]:
    """执行第 6 章全量 LOOCV 评测并拟合导出轻量化逻辑回归 JSON 模型。"""
    eval_trials, excluded_smooth, audit = load_chapter6_dataset(data_dir=data_dir, baseline_csv=baseline_csv)
    loocv_summary = run_loocv(eval_trials, cfg=cfg)

    baselines = [tr for tr in eval_trials if tr.is_baseline]
    full_env = build_baseline_envelope(
        baselines,
        dz_step_mm=cfg.dz_step_mm,
        z_max_mm=cfg.z_max_mm,
        k_sigma=cfg.k_sigma,
        ema_alpha=cfg.ema_alpha,
        window_steps=cfg.window_steps,
    )
    X_all, y_all = _build_fold_training_matrices(eval_trials, full_env, cfg)
    full_model = fit_logistic_regression(X_all, y_all, l2_reg=cfg.l2_reg)

    smooth_audit: list[dict[str, Any]] = []
    for tr in excluded_smooth:
        zg, fs, X = extract_causal_features(
            tr.z_mm,
            tr.force_n,
            tr.t_s,
            full_env,
            dz_step_mm=cfg.dz_step_mm,
            window_steps=cfg.window_steps,
            ema_alpha=cfg.ema_alpha,
            margin_n=cfg.margin_n,
            scale_floor_n=cfg.scale_floor_n,
        )
        probs = predict_probabilities(X, full_model)
        hit, warn_z, warn_f = detect_sustained_alarm(
            zg, fs, probs, cfg.prob_threshold, cfg.confirm_steps
        )
        smooth_audit.append(
            {
                "trial_id": tr.trial_id,
                "peak_force_n": float(np.max(fs)),
                "max_prob": float(np.max(probs)),
                "alarm_triggered": bool(hit),
                "alarm_depth_mm": warn_z,
                "alarm_force_n": warn_f,
            }
        )

    payload = {
        "schema": "hidden_rock_logreg_v1",
        "allowed_input_channels": list(ALLOWED_INPUT_CHANNELS),
        "feature_names": list(FEATURE_NAMES),
        "standardization": {
            "mean": [float(v) for v in full_model["mean"]],
            "std": [float(v) for v in full_model["std"]],
        },
        "weights": [float(v) for v in full_model["weights"]],
        "bias": float(full_model["bias"]),
        "decision": asdict(cfg),
        "baseline_envelope": {
            "z_grid_mm": [float(v) for v in full_env["z_grid_mm"]],
            "mean_n": [float(v) for v in full_env["mean_n"]],
            "std_n": [float(v) for v in full_env["std_n"]],
            "upper_n": [float(v) for v in full_env["upper_n"]],
            "slope_upper_n_per_mm": [float(v) for v in full_env["slope_upper_n_per_mm"]],
        },
        "dataset_audit": audit,
        "smooth_excluded_audit": smooth_audit,
        "loocv_summary": {
            k: v for k, v in loocv_summary.items() if k != "per_trial"
        },
        "loocv_per_trial": loocv_summary["per_trial"],
    }

    out = Path(output_path)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")
    return payload


def load_exported_model(model_path: str | Path = DEFAULT_MODEL_OUTPUT) -> dict[str, Any]:
    path = Path(model_path)
    if not path.is_file():
        raise FileNotFoundError(f"未找到隐伏石块模型 JSON: {path}")
    data = json.loads(path.read_text(encoding="utf-8"))
    if data.get("schema") != "hidden_rock_logreg_v1":
        raise ValueError(f"模型 schema 不匹配: {data.get('schema')!r}")
    return data


def predict_curve_from_model(
    z_mm: Sequence[float] | np.ndarray,
    force_n: Sequence[float] | np.ndarray,
    t_s: Sequence[float] | np.ndarray,
    model_dict: dict[str, Any],
) -> dict[str, Any]:
    """仅使用导出 JSON 与轴向通道 ``(z_mm, force_n, t_s)`` 对曲线执行因果推断。"""
    dec = model_dict["decision"]
    env = model_dict["baseline_envelope"]
    zg, fs, X = extract_causal_features(
        z_mm,
        force_n,
        t_s,
        env,
        dz_step_mm=float(dec["dz_step_mm"]),
        window_steps=int(dec["window_steps"]),
        ema_alpha=float(dec["ema_alpha"]),
        margin_n=float(dec["margin_n"]),
        scale_floor_n=float(dec["scale_floor_n"]),
    )
    model_params = {
        "weights": model_dict["weights"],
        "bias": model_dict["bias"],
        "mean": model_dict["standardization"]["mean"],
        "std": model_dict["standardization"]["std"],
    }
    probs = predict_probabilities(X, model_params)
    hit, warn_z, warn_f = detect_sustained_alarm(
        zg,
        fs,
        probs,
        float(dec["prob_threshold"]),
        int(dec["confirm_steps"]),
    )
    return {
        "z_grid_mm": zg,
        "force_smooth_n": fs,
        "features": X,
        "probabilities": probs,
        "alarm_triggered": bool(hit),
        "alarm_depth_mm": warn_z,
        "alarm_force_n": warn_f,
        "max_probability": float(np.max(probs)),
        "peak_force_n": float(np.max(fs)),
        "z_max_mm": float(zg[-1]),
    }


def _parse_bool_flag(raw: Any, default: bool = True) -> bool:
    if raw is None:
        return default
    if isinstance(raw, bool):
        return raw
    txt = str(raw).strip().lower()
    if txt in ("true", "1", "yes", "on"):
        return True
    if txt in ("false", "0", "no", "off"):
        return False
    return default


def load_rover_validation_axial_series(input_path: str | Path) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """加载车载无岩验证输入（支持独立 CSV 或 ``ExperimentRecorder`` 试次目录）。"""
    target = Path(input_path)
    if target.is_dir():
        axes_path = target / "axes.csv"
        sensor_path = target / "sensor.csv"
        if not (axes_path.is_file() and sensor_path.is_file()):
            raise FileNotFoundError(f"试次目录缺少 axes.csv 或 sensor.csv: {target}")
        axes_samples: list[tuple[int, float]] = []
        with axes_path.open("r", encoding="utf-8-sig", newline="") as fp:
            for row in csv.DictReader(fp):
                if not _parse_bool_flag(row.get("pen_fresh"), False):
                    continue
                val_txt = str(row.get("pen_mm") or "").strip()
                if not val_txt:
                    continue
                axes_samples.append((int(row["t_mono_ns"]), float(val_txt)))
        if not axes_samples:
            raise ValueError(f"axes.csv 无任何 pen_fresh=True 的有效贯入位移采样: {axes_path}")

        axes_t = np.asarray([p[0] for p in axes_samples], dtype=np.int64)
        axes_z = np.asarray([p[1] for p in axes_samples], dtype=np.float64)

        sens_t: list[int] = []
        sens_z: list[float] = []
        sens_f: list[float] = []
        j = 0
        with sensor_path.open("r", encoding="utf-8-sig", newline="") as fp:
            for row in csv.DictReader(fp):
                if not _parse_bool_flag(row.get("valid"), True):
                    continue
                f_txt = str(row.get("force_zeroed_n") or "").strip() or str(row.get("force_n") or "").strip()
                if not f_txt:
                    continue
                t_ns = int(row["t_mono_ns"])
                while j + 1 < len(axes_t) and axes_t[j + 1] <= t_ns:
                    j += 1
                # 仅接受时间差 <= 250 ms 的最新新鲜位置，严禁使用断数前很久的过期值
                if abs(int(t_ns) - int(axes_t[j])) > 250_000_000:
                    continue
                if j + 1 < len(axes_t) and axes_t[j] <= t_ns <= axes_t[j + 1]:
                    span = axes_t[j + 1] - axes_t[j]
                    alpha = ((t_ns - axes_t[j]) / span) if span > 0 else 0.0
                    z_val = axes_z[j] + alpha * (axes_z[j + 1] - axes_z[j])
                else:
                    z_val = axes_z[j]
                sens_t.append(t_ns)
                sens_z.append(float(z_val))
                sens_f.append(float(f_txt))
        if not sens_t:
            raise ValueError(f"sensor.csv 与 axes.csv 无可对齐的有效同步样本: {target}")
        t0 = sens_t[0]
        return (
            np.asarray(sens_z, dtype=np.float64),
            np.asarray(sens_f, dtype=np.float64),
            np.asarray([(ts - t0) * 1e-9 for ts in sens_t], dtype=np.float64),
        )

    if not target.is_file():
        raise FileNotFoundError(f"未找到车载验证 CSV: {target}")

    with target.open("r", encoding="utf-8-sig", newline="") as fp:
        reader = csv.DictReader(fp)
        cols = list(reader.fieldnames or [])
        z_col = next((c for c in ("z_mm", "pen_mm", "s_mm", "贯入深度/mm", "贯入电机位置/mm") if c in cols), None)
        f_col = next((c for c in ("force_n", "force_zeroed_n", "All_axial_N", "拉压力/n") if c in cols), None)
        t_col = next((c for c in ("t_s", "Time_s", "t_mono_ns", "时间戳/ms") if c in cols), None)
        if z_col is None or f_col is None:
            raise ValueError(f"无法识别深度/轴向力列名，现有列: {cols}")

        z_vals: list[float] = []
        f_vals: list[float] = []
        t_vals: list[float] = []
        for idx, row in enumerate(reader):
            if "pen_fresh" in cols and not _parse_bool_flag(row.get("pen_fresh"), False):
                continue
            if "valid" in cols and not _parse_bool_flag(row.get("valid"), True):
                continue
            zt = str(row.get(z_col) or "").strip()
            ft = str(row.get(f_col) or "").strip()
            if not zt or not ft:
                continue
            z_vals.append(float(zt))
            f_vals.append(float(ft))
            if t_col is None:
                t_vals.append(idx * 0.02)
            elif t_col == "t_mono_ns":
                t_vals.append(float(row[t_col]) * 1e-9)
            elif t_col == "时间戳/ms":
                t_vals.append(float(row[t_col]) / 1000.0)
            else:
                t_vals.append(float(row[t_col]))
    if not z_vals:
        raise ValueError(f"车载验证文件无有效同步采样点: {target}")
    t_arr = np.asarray(t_vals, dtype=np.float64)
    return (
        np.asarray(z_vals, dtype=np.float64),
        np.asarray(f_vals, dtype=np.float64),
        t_arr - t_arr[0],
    )


def validate_rover_inputs(
    paths: Sequence[str | Path],
    model_path: str | Path = DEFAULT_MODEL_OUTPUT,
) -> list[dict[str, Any]]:
    """使用导出模型离线检验后续 7.4 节车载无岩曲线（或其他试次目录/CSV）。"""
    model = load_exported_model(model_path)
    reports: list[dict[str, Any]] = []
    for raw_path in paths:
        z_mm, force_n, t_s = load_rover_validation_axial_series(raw_path)
        pred = predict_curve_from_model(z_mm, force_n, t_s, model)
        reports.append(
            {
                "input_path": str(raw_path),
                "n_raw_samples": int(len(z_mm)),
                "z_max_mm": pred["z_max_mm"],
                "peak_force_n": pred["peak_force_n"],
                "max_probability": pred["max_probability"],
                "alarm_triggered": pred["alarm_triggered"],
                "alarm_depth_mm": pred["alarm_depth_mm"],
                "alarm_force_n": pred["alarm_force_n"],
                "verdict": "false_alarm_on_baseline" if pred["alarm_triggered"] else "clean_no_false_alarm",
            }
        )
    return reports


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="第 7 章隐伏石块离线 LOOCV 训练导出与车载曲线验证")
    parser.add_argument("--data-dir", type=Path, default=DEFAULT_CH6_DATA_DIR, help="第 6 章含石块试验根目录")
    parser.add_argument("--baseline-csv", type=Path, default=DEFAULT_NORMAL_BASELINE_CSV, help="第 6 章无石基准仿真 CSV")
    parser.add_argument("--output", "-o", type=Path, default=DEFAULT_MODEL_OUTPUT, help="模型 JSON 导出路径")
    parser.add_argument("--model", "-m", type=Path, default=DEFAULT_MODEL_OUTPUT, help="--validate-rover-csv 使用的模型路径")
    parser.add_argument(
        "--validate-rover-csv",
        action="append",
        default=[],
        help="预留 7.4 节车载无岩曲线 CSV 或试次归档目录路径（可重复传入多个）",
    )
    args = parser.parse_args(argv)

    if args.validate_rover_csv:
        reports = validate_rover_inputs(args.validate_rover_csv, model_path=args.model)
        print(json.dumps({"schema": "rover_baseline_validation_v1", "results": reports}, ensure_ascii=False, indent=2))
        return 0

    payload = train_and_export_model(
        data_dir=args.data_dir,
        baseline_csv=args.baseline_csv,
        output_path=args.output,
    )
    loocv = payload["loocv_summary"]
    lr = loocv["logreg"]
    st = loocv["single_threshold"]
    lead = loocv["lead_warning_depth_mm"]
    print(f"[hidden_rock_73] 模型已导出 -> {args.output}")
    print(
        f"  评估试次: 基准 {loocv['n_baselines']} 条 + 触石 {loocv['n_rock_trials']} 条"
        f"（单列平滑剔除 {len(payload['smooth_excluded_audit'])} 条）"
    )
    print(
        f"  因果逻辑回归 (p>={payload['decision']['prob_threshold']:.2f}, 连续 {payload['decision']['confirm_steps']} 步): "
        f"误报={lr['false_positives']}/{loocv['n_baselines']} ({lr['false_alarm_rate']:.1%}), "
        f"漏报={lr['false_negatives']}/{loocv['n_rock_trials']} ({lr['miss_rate']:.1%})"
    )
    print(
        f"  单一力阈值 ({st['threshold_n']:.1f} N): "
        f"误报={st['false_positives']}/{loocv['n_baselines']} ({st['false_alarm_rate']:.1%}), "
        f"漏报={st['false_negatives']}/{loocv['n_rock_trials']} ({st['miss_rate']:.1%})"
    )
    print(
        f"  相对 {st['threshold_n']:.1f} N 提前预警深度 (共 {lead['compared_trials']} 条触达): "
        f"均值={lead['mean_mm']:.2f} mm, 中位={lead['median_mm']:.2f} mm, "
        f"范围=[{lead['min_mm']:.2f}, {lead['max_mm']:.2f}] mm"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

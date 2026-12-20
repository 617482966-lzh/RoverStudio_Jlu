# -*- coding: utf-8 -*-
"""复用 ``pen/apps/penetrometer_control_v2/plot_renderer.py``，避免路径同名遮蔽。"""

from __future__ import annotations

import importlib.util
import sys
from pathlib import Path

_THIS_DIR = Path(__file__).resolve().parent
_IS_FROZEN = bool(getattr(sys, "frozen", False))
_BUNDLE_DIR = Path(getattr(sys, "_MEIPASS", _THIS_DIR))
_PROJECT_ROOT = _BUNDLE_DIR if _IS_FROZEN else _THIS_DIR.parent

_CANDIDATES = (
    _BUNDLE_DIR / "_pen_renderer" / "plot_renderer.py",
    _PROJECT_ROOT / "pen" / "apps" / "penetrometer_control_v2" / "plot_renderer.py",
)

_RENDERER_PATH = next((p for p in _CANDIDATES if p.is_file()), None)
if _RENDERER_PATH is None:
    raise FileNotFoundError("未找到 pen V2 的 plot_renderer.py")

_SPEC = importlib.util.spec_from_file_location("_pen_v2_plot_renderer", _RENDERER_PATH)
if _SPEC is None or _SPEC.loader is None:
    raise ImportError(f"无法加载绘图渲染器: {_RENDERER_PATH}")
_MOD = importlib.util.module_from_spec(_SPEC)
_SPEC.loader.exec_module(_MOD)

TimeSeriesPlotRenderer = _MOD.TimeSeriesPlotRenderer
XYCurvePlotRenderer = _MOD.XYCurvePlotRenderer

__all__ = ["TimeSeriesPlotRenderer", "XYCurvePlotRenderer"]

# -*- mode: python ; coding: utf-8 -*-

from pathlib import Path
import sys

app_dir = Path(SPECPATH).resolve()
project_root = app_dir.parent
pen_root = project_root / "pen"
vendor_dir = pen_root / "vendor"
conda_bin = Path(sys.executable).resolve().parent / "Library" / "bin"

required_dlls = (
    "libcrypto-3-x64.dll",
    "libssl-3-x64.dll",
    "liblzma.dll",
    "LIBBZ2.dll",
    "libexpat.dll",
    "ffi.dll",
    "ffi-7.dll",
    "ffi-8.dll",
    "sqlite3.dll",
)
binaries = [
    (str(conda_bin / dll_name), ".")
    for dll_name in required_dlls
    if (conda_bin / dll_name).is_file()
]

datas = [
    (str(app_dir / "main_window.ui"), "."),
    (str(app_dir / "port_selector.py"), "."),
    (str(app_dir / "steering_wheel.py"), "."),
    (str(app_dir / "vision_bridge.py"), "."),
    (str(app_dir / "vision_panel.py"), "."),
    (str(app_dir / "d455f_imu.py"), "."),
    (str(app_dir / "README.md"), "."),
    (str(app_dir / "picture" / "jlu.png"), "picture"),
    (str(app_dir / "picture" / "jlu.ico"), "picture"),
    (str(project_root / "protocol" / "motor_sdo_objects.json"), "protocol"),
    (str(pen_root / "apps" / "penetrometer_control_v2" / "plot_renderer.py"), "_pen_renderer"),
    (str(vendor_dir / "Automation"), "vendor/Automation"),
]

analysis = Analysis(
    [str(app_dir / "main.py")],
    pathex=[str(app_dir), str(project_root), str(pen_root), str(vendor_dir)],
    binaries=binaries,
    datas=datas,
    hiddenimports=[
        "d455f_imu",
        "matplotlib.backends.backend_qtagg",
        "minimalmodbus",
        "sensor_2",
        "sensor_2.communication",
        "sensor_2.controller",
    ],
    hookspath=[],
    hooksconfig={},
    runtime_hooks=[],
    excludes=[
        "torch", "torchvision", "torchaudio", "scipy", "pandas",
        "numba", "sympy", "IPython", "notebook", "pytest",
    ],
    noarchive=False,
    optimize=0,
)

analysis.binaries = [
    entry for entry in analysis.binaries
    if Path(entry[0]).name.lower() != "icuuc.dll"
    and not (
        Path(entry[0]).name.lower().startswith("icudt")
        and Path(entry[0]).name.lower().endswith(".dll")
    )
]

pyz = PYZ(analysis.pure)

exe = EXE(
    pyz,
    analysis.scripts,
    [],
    exclude_binaries=True,
    name="rover_fusion_control",
    debug=False,
    bootloader_ignore_signals=False,
    strip=False,
    upx=True,
    console=False,
    disable_windowed_traceback=False,
    argv_emulation=False,
    target_arch=None,
    codesign_identity=None,
    entitlements_file=None,
    icon=str(app_dir / "picture" / "jlu.ico"),
)

collection = COLLECT(
    exe,
    analysis.binaries,
    analysis.datas,
    strip=False,
    upx=True,
    upx_exclude=[],
    name="rover_fusion_control",
)

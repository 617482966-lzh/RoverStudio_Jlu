# -*- coding: utf-8 -*-
"""Eye-in-Hand (Mount A) calibration & visual-guided penetration GUI package.

Sole executable main program: ``hand_eye_calibration.gui_app`` (launched via
root ``run_hand_eye_gui.cmd`` or ``python hand_eye_calibration/gui_app.py``).

Submodules:
- ``gui_app``: PySide6 desktop workbench (Dark/Light themes, GP290 11x8 live overlay,
  safety interlocks, Z-axis touch-off & C7 taping hover, 3-stop Mount A calibration,
  D455F IMU heading-hold anti-drift, and Verify/Work two-stage penetration).
- ``adapters``: Read-only hardware adapters, bidirectional safety interlocks,
  vision-freeze decorators, COM port resolution, and GP290 simulator.
- ``calibration_workflow``: GP290 11x8 semi-automatic calibration library.
- ``visual_penetration_workflow``: Online visual-guided two-stage plunge library.
- ``imu_heading``: D455F built-in 6-axis IMU heading-hold controller.
- ``hardware_interfaces``: RealSense D455F RGB-D capture (with transient 0x8007001f retry),
  chassis 115200 8N1 bridge, RS-485 Z-axis wrapper, and offline mocks.
- ``geometry_utils``: Depth ROI sampling, sub-pixel refinement, SO(3)/SE(3) & ray-plane math.
"""

__all__ = ["__version__"]
__version__ = "2.0.0"

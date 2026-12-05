@echo off
setlocal
cd /d "%~dp0"
set "ROVER_GUI_PYTHON=C:\Users\www61\anaconda3\envs\common\python.exe"
if not exist "%ROVER_GUI_PYTHON%" set "ROVER_GUI_PYTHON=python"
"%ROVER_GUI_PYTHON%" -c "import PySide6, serial" >nul 2>&1
if errorlevel 1 (
    echo PySide6 or pyserial is missing in this Python environment.
    echo Install with: python -m pip install PySide6 pyserial
    pause
    exit /b 1
)
"%ROVER_GUI_PYTHON%" "%~dp0chassis_control_gui.py"
set "ROVER_GUI_RESULT=%ERRORLEVEL%"
if not "%ROVER_GUI_RESULT%"=="0" pause
exit /b %ROVER_GUI_RESULT%

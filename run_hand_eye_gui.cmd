@echo off
setlocal
cd /d "%~dp0"
set "PY_EXE=C:\Users\www61\anaconda3\envs\common\python.exe"
if exist "%PY_EXE%" (
    "%PY_EXE%" "hand_eye_calibration\gui_app.py" %*
) else (
    python "hand_eye_calibration\gui_app.py" %*
)
if errorlevel 1 pause

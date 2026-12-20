@echo off
setlocal
cd /d "%~dp0.."
set "PY_EXE=C:\Users\www61\anaconda3\envs\common\python.exe"
if exist "%PY_EXE%" (
    "%PY_EXE%" "fusion_control\main.py"
) else (
    python "fusion_control\main.py"
)
if errorlevel 1 pause

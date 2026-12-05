@echo off
setlocal
cd /d "%~dp0"
set "ROVER_PYTHON=C:\Users\www61\anaconda3\envs\common\python.exe"
if not exist "%ROVER_PYTHON%" (
    echo Python not found: %ROVER_PYTHON%
    pause
    exit /b 1
)
echo Testing COM9 at 115200 baud.
echo This test sends five ZERO-SPEED frames only.
echo No nonzero motion commands will be sent.
echo.
"%ROVER_PYTHON%" "%~dp0chassis_diagnostic.py" --port COM9 --seconds 2 --zero-probe --brief --output "%~dp0diagnostics\com9_local_test.json"
set "ROVER_TEST_RESULT=%ERRORLEVEL%"
echo.
echo Test exit code: %ROVER_TEST_RESULT%
echo Result: %~dp0diagnostics\com9_local_test.json
pause
exit /b %ROVER_TEST_RESULT%

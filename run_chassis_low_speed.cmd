@echo off
setlocal
cd /d "%~dp0"
set "ROVER_PYTHON=C:\Users\www61\anaconda3\envs\common\python.exe"
if not exist "%ROVER_PYTHON%" (
    echo Python not found: %ROVER_PYTHON%
    pause
    exit /b 1
)
echo LOW-SPEED MOTION TEST - COM9
echo Forward command: 0.01 m/s for 20 seconds, nominal travel 20 cm.
echo This is timed motion; actual distance is not measured.
echo Then zero-speed commands are sent for 1 second.
echo.
echo Wait at least 25 seconds after chassis power-on.
echo Keep the path clear and physical power cutoff available.
echo Keep the 2.4G controller neutral during this test.
echo The firmware does NOT stop automatically on communication loss.
echo Ctrl+C requests serial stopping; power off if the vehicle keeps moving.
echo Close this window to cancel, or press a key to begin ONE test.
pause
"%ROVER_PYTHON%" "%~dp0chassis_motion_test.py" --port COM9 --distance-m 0.20 --move --output "%~dp0diagnostics\com9_low_speed_test.json"
set "ROVER_TEST_RESULT=%ERRORLEVEL%"
echo.
echo Test exit code: %ROVER_TEST_RESULT%
echo Result: %~dp0diagnostics\com9_low_speed_test.json
echo If the vehicle is still moving, use physical power cutoff.
pause
exit /b %ROVER_TEST_RESULT%

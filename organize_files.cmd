@echo off
setlocal
cd /d "%~dp0"
set "ROVER_ARCHIVE_PYTHON=%USERPROFILE%\anaconda3\envs\common\python.exe"
if not exist "%ROVER_ARCHIVE_PYTHON%" set "ROVER_ARCHIVE_PYTHON=python"
"%ROVER_ARCHIVE_PYTHON%" "%~dp0scripts\organize_files.py" --apply
set "ROVER_ARCHIVE_RESULT=%ERRORLEVEL%"
echo.
if not "%ROVER_ARCHIVE_RESULT%"=="0" echo Archive failed. See the error above.
pause
exit /b %ROVER_ARCHIVE_RESULT%

@echo off
setlocal
set "PYTHONHOME="
set "PYTHONPATH="
where py >nul 2>nul
if errorlevel 1 (
    python -B -X utf8 "%~dp0launch.py" %*
) else (
    py -3 -B -X utf8 "%~dp0launch.py" %*
)
set "launch_result=%errorlevel%"
if not "%launch_result%"=="0" pause
exit /b %launch_result%
